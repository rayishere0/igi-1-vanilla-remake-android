/* Stage-1/2 active-ragdoll solver: our own behaviour recreation, NOT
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
#define RD_WORLD_POINTS 27   /* max envelope contact points/body */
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
    float a2 = rd_dot(r, r);
    if (a2 < 0.01f) {   /* |r|<0.1 rad: series, err <1e-7; this is
                           nearly every contact/joint correction */
        float sc = 0.5f * (1.0f - a2/24.0f + a2*a2/1920.0f);
        RdQuat q = { 1.0f - a2/8.0f + a2*a2/384.0f, r.x*sc, r.y*sc, r.z*sc };
        return q;
    }
    float a = sqrtf(a2);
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
    float seg_len;                /* |b_local-a_local|, fixed at seed */
    int index;                    /* rd_body_defs index (contact table) */
    RdVec contact_local[RD_WORLD_POINTS];  /* envelope spheres, seed-fixed */
    float contact_r[RD_WORLD_POINTS], contact_reach;
    int n_contact_pts;
    float margin;                 /* contact margin (rd_set_contact_margin) */
    int contact;
    RdVec contact_n[4];           /* distinct normals this substep */
    float contact_fric[4];
    int contact_nn;
} RdBody;

typedef struct RdJoint {
    int parent, child;
    RdVec anchor_p, anchor_c;     /* local anchors, exact at seed */
    float lo[3], hi[3];           /* rotation-vector limits, radians */
    RdQuat seed_rel;              /* muscle-tone target */
    RdQuat crumple_rel;           /* stationary buckling target */
    RdVec crumple_drv;            /* rv(crumple_rel * seed_rel^-1), fixed */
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

/* ---- stage-2 death profile -----------------------------------------
 * stationary: 0 = moving exactly as stage 1, 1 = standing still.
 * Integration derives it from the soldier's tracked horizontal speed
 * (e.g. 1 at <=0.25 m/s, 0 at >=1.2 m/s, smooth between); the solver
 * guesses no guest field. Impulse class is likewise the caller's
 * damage-class knowledge (no weapon is identified): NORMAL is
 * restrained, HEAVY is a whole-body toss and overrides the stationary
 * crumple, NONE is a plain collapse. */
enum { RD_IMPULSE_NORMAL = 0, RD_IMPULSE_HEAVY = 1, RD_IMPULSE_NONE = 2 };

/* ---- stage-2 generic world colliders (LOCAL sim frame, metres) -----
 * A bounded static list the integration fills from whatever guest
 * seam it can prove (raycast cache, object boxes, terrain planes):
 * the solver knows nothing about guest memory. All coordinates are
 * local (see frame note above); convert absolute points with
 * rd_from_world_d() before building colliders. PLANE: unit normal n,
 * d = dot(n, point). BOX: oriented box (AABB = identity q), centre +
 * half extents. SPHERE: centre + radius. friction < 0 = default by
 * normal (grippy floors, slippery walls); otherwise 0..1 scales the
 * tangential damping rate. id is the caller's, echoed in diagnostics
 * only. Bodies collide as spheres sampled along each capsule segment
 * (the envelope contact tracks, see RD_WORLD_POINTS),
 * so sharp concave detail is outside the stated limits. */
#define RD_WORLD_MAX 32
/* Contact points per body, at most: measured visual-envelope tracks
 * (see rd_contact_tracks), NOT one bone-line capsule. The old flat 5
 * samples of an undersized capsule failed twice over: the clothed
 * retail mesh sits 3-7 cm proud of those radii on every limb (shin
 * 6.5, glove 5.2, boot 4.4, thigh 4.5 cm, derived from skinned mesh
 * vertices, typical skeleton-1 soldiers), so a perfect solve still
 * drew limbs in the floor; and an 11.1 cm shin sample gap let a convex
 * edge (crate top, beam, stair nosing) sit up to 3.7 cm inside the
 * capsule between spheres (measured 1.0-2.8 cm at sleep). Flat faces
 * only ever had the envelope half. Tracks are therefore dense along
 * every centreline AND along the offset front/back/side bulges, with
 * spacing chosen so the midway dip of each track stays ~0.4 cm or
 * less; sparse envelope spheres alone would reintroduce the edge gap
 * and dense thin samples alone would still sink visually. */
enum { RD_WORLD_PLANE = 0, RD_WORLD_BOX = 1, RD_WORLD_SPHERE = 2 };
typedef struct RdCollider {
    int type, id;
    RdVec n;                      /* plane unit normal */
    float d;                      /* plane offset */
    RdVec centre, half;           /* box/sphere */
    RdQuat q;                     /* box orientation */
    float radius;                 /* sphere */
    float friction;               /* <0 default, else 0..1 */
    float bound_r;                /* broadphase, set by rd_set_world */
} RdCollider;

/* ---- triangle-mesh world collision (LOCAL sim frame, metres) -------
 * Real nearby world triangles (walls, crates, roofs, doorways) in
 * the same local frame as the generic colliders above: x/y relative
 * to the seed pelvis, z relative to the latched ground (ground
 * z = 0), float metres. Integration extracts them, converts absolute
 * points in double (rd_from_world_d or equivalent -- absolute
 * float32 at z ~42581 m would re-import the PR #40 ulp bug), and
 * installs them with rd_set_triangles()/rd_set_triangles_xyz(),
 * again between steps if it refreshes a cache. The solver knows
 * nothing about guest memory, renderer formats or materials.
 *
 * Triangles are DOUBLE-SIDED and zero-thickness: retail walls are
 * routinely one quad with no back face, so winding is ignored for
 * solidity. Which side is "out" is decided per body sample point
 * from the side the point was on at the start of the substep, and
 * latched in a small side cache while the point stays near the
 * face -- a centre nudged a few mm across the plane by a joint is
 * pushed back to the side it came from, never sucked through to
 * the other side (the failure mode of a naive closest-point normal
 * on a thin wall). The latch is released legitimately: in an
 * edge/vertex region the current sign wins (the centre is not over
 * the face, so rounding a crate/wall edge and re-approaching the
 * other face works), entries expire a couple of steps after the
 * point leaves the neighbourhood, and a centre found well beyond
 * capsule radius on the other side is believed rather than yanked
 * back. On top of the discrete sphere-vs-triangle contact there is
 * a swept test: the segment from the sample point's substep-start
 * position to its current position is tested against the triangle
 * itself, so even the 50 mm toe radius cannot be jumped over.
 * (Arithmetic: h <= 1.5625 ms (32 substeps at dt=0.05, 22 at 30 Hz),
 * centre speed capped at 12 m/s and angular at 12 rad/s, so a centre
 * travels at most ~19 mm of integration per substep, plus rotation
 * at the sample's lever arm -- comparable to the smallest sample
 * radii, which is exactly why
 * the swept test exists rather than a claim that discrete sampling
 * is enough.) Penetration that already existed at substep start is
 * eased out at RD_RECOVERY_MPS like ground/world/self; new impact
 * penetration is stopped at full stiffness. A sample CENTRE must
 * start on the correct side of a face: capsule overlap at seed
 * (died leaning on a wall/crate) eases out, a centre already
 * through the wall is believed to be on that side.
 *
 * Bounded, no allocation: at most RD_TRI_MAX triangles (if more are
 * supplied, the nearest to the seed pelvis by AABB distance are
 * kept, so an over-generous extractor degrades coverage, not the
 * corpse), a static BVH built at install (leaves of <= 4), at most
 * RD_TRI_PER_POINT nearest candidate triangles per capsule sample
 * point per detection. RD_TRI_MAX may be redefined before including
 * this header (e.g. 4096); note RdSim embeds the mesh, so the
 * default 2048 adds ~245 KB per RdSim (273 KB total, measured) --
 * integration with
 * many static soldier slots should count that before raising it. */
#ifndef RD_TRI_MAX
#define RD_TRI_MAX 2048
#endif
#define RD_TRI_NODE_MAX RD_TRI_MAX
/* 5, not 8: neighbouring envelope spheres already re-solve the same
 * faces, and coplanar retail tiles filled the old list; 5 nearest
 * still covers a corner (3 planes) plus tiles. Host suites (crate
 * edges, doorway, hollow room, sink) are the check. */
#define RD_TRI_PER_POINT 5
#define RD_TRI_CONTACT_MAX (RD_BODIES*RD_WORLD_POINTS*RD_TRI_PER_POINT)
#define RD_TRI_SIDE_SLOTS 1024
#define RD_TRI_MARGIN 0.12f      /* candidate reach beyond radius, m */
/* Contact-cache movement budget, m: detection (BVH + closest point
 * for every envelope point) is rebuilt only once some body has moved
 * this far (centre + rotation x reach) since the last detection.
 * RD_TRI_MARGIN/ground/self margins (0.12) exceed this plus the
 * worst one-substep point travel (~3 cm at the speed caps) plus
 * constraint corrections, so a cached list cannot miss a contact
 * that can be reached before the next rebuild. */
#define RD_CACHE_MOVE 0.030f
#define RD_CACHE_MARGIN 0.12f
typedef struct RdTriangle {
    RdVec v[3];                   /* local metres, winding ignored */
    float friction;               /* <0 default by normal, else 0..1 */
    int id;                       /* caller's, echoed in diagnostics */
} RdTriangle;
typedef struct RdTri {            /* internal: + unit normal */
    RdVec v[3], n;
    float lo[3], hi[3], cen[3];   /* cached AABB + centroid (BVH build) */
    float friction, near_d2;
    int id;
} RdTri;
typedef struct RdTriNode {
    float lo[3], hi[3];
    int a, b, n;                  /* n>0: leaf, a=first order index;
                                     n=0: internal, a/b = children */
} RdTriNode;
typedef struct RdTriContact {
    int tri, body, point;
    float side, allow;            /* latched face side, pen. budget */
} RdTriContact;
typedef struct RdTriSide { int key; unsigned stamp; float side; } RdTriSide;
/* Caller-owned triangle storage (see note above). One mesh may be
 * attached to at most one sim at a time; the caller owns lifetime
 * and must detach (rd_attach_tri_mesh(s, NULL)) before reusing it
 * for another sim. Counts/stats stay in RdSim. */
typedef struct RdTriMesh {
    RdTri tri[RD_TRI_MAX];
    RdTriNode tri_node[RD_TRI_NODE_MAX];
    int tri_order[RD_TRI_MAX];
    RdTriContact tri_contact[RD_TRI_CONTACT_MAX];
    RdTriSide tri_side[RD_TRI_SIDE_SLOTS];
} RdTriMesh;
/* Queryable counts for one log line. Contact counts are solve
 * counts (a resting contact counts once per constraint pass, the
 * same convention as world_contacts) and are cumulative since
 * rd_init, across triangle refreshes; face+edge+ccd = contacts. */
typedef struct RdTriStats {
    int triangles, rejected, nodes, contacts_last_substep, last_id;
    unsigned contacts, face_contacts, edge_contacts, ccd_contacts;
    unsigned candidates, broadphase_tests, overflow;
    unsigned ground_contacts, world_contacts;
} RdTriStats;
/* Penetration metrics for the sleep log (rd_penetration_metrics).
 * Depths are capsule-SURFACE penetration in metres (>0 inside,
 * <0 clearance), the contact tracks plus their
 * midpoints, NOT only the solver's own contact samples, so a sampling
 * residual shows up instead of reading zero. -1 = source absent.
 * Triangle depth is radius - distance to the zero-thickness
 * triangle: exact for a centre outside the solid, an under-read
 * for a centre deep inside closed geometry, and blind to a limb
 * that has passed wholly through a face (the side latch/CCD are
 * what prevent that; this is a depth gauge, not a tunnelling
 * detector). contacts = dense samples within 2 mm of touching. */
#define RD_PEN_API 1
#define RD_SLEEP_PEN_MAX 0.006f   /* sleep refused above this, m */
typedef struct RdPenMetrics {
    float worst, ground, triangle, world;
    int body, ground_body, triangle_body, world_body, tri_id, contacts;
} RdPenMetrics;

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
    float ground_allow[RD_BODIES][RD_WORLD_POINTS];
    float self_allow[RD_BODIES][RD_BODIES];
    unsigned adj_mask[RD_BODIES];
    /* Stage-2 profile (defaults reproduce stage 1 exactly). */
    float stationary;             /* 0 moving .. 1 standing still */
    int impulse_class;
    unsigned variant;             /* deterministic crumple variation */
    float crumple_t0, crumple_t1; /* buckling target schedule, s */
    float support_end;            /* eccentric support fully gone, s */
    RdVec hit_dir;                /* last impulse dir, local, or zero */
    /* Stage-2 world. ground_on=0 only when world colliders replace
     * the latched plane; world_min_z then bounds the below-ground
     * validation instead of the latched z. */
    RdCollider world[RD_WORLD_MAX];
    int world_n, ground_on;
    float world_min_z;
    float world_allow[RD_BODIES][RD_WORLD_MAX][RD_WORLD_POINTS];
    unsigned world_contacts, world_pairs;
    int world_last_id;
    float cur_h;
    int world_pair[RD_BODIES*RD_WORLD_MAX][2], world_pair_n;
    int world_replace;            /* colliders replace latched plane */
    float colliders_min_z;
    unsigned ground_contacts;     /* contacts by type, for logging */
    /* Triangle mesh (see RdTriangle note). tri_replace mirrors
     * world_replace; the latched plane is off only while at least
     * one installed source replaces it (rd_ground_recompute). */
    RdTriMesh *tri_mesh;          /* caller-owned, may be NULL */
    int tri_n, tri_rejected, tri_replace;
    float tri_min_z;
    int tri_node_n, tri_contact_n;
    RdVec tri_prev_p[RD_BODIES][RD_WORLD_POINTS]; /* substep start */
    unsigned tri_stamp, tri_contacts, tri_face_contacts;
    unsigned tri_edge_contacts, tri_ccd_contacts, tri_candidates;
    unsigned tri_broadphase_tests, tri_overflow;
    int tri_last_id;
    /* Contact margin hook (default 0). The envelope tracks already
     * carry the measured mesh; this stays only as a uniform knob
     * nothing in integration sets. */
    float contact_margin;
    unsigned pen_sleep_refusals, pen_sweeps;
    float pen_refuse_for;         /* s spent quiet but penetrated */
    int slept_penetrated;         /* refusal cap hit, see rd_step */
    RdPenMetrics last_pen;        /* metrics at the sleep decision */
    /* Contact cache (perf): detection pose + active ground/self sets.
     * Allowances of listed contacts are re-measured every substep
     * (see rd_contact_budgets); only detection is cached. */
    int cache_valid;
    unsigned cache_detections;
    RdVec cache_pos[RD_BODIES]; RdQuat cache_q[RD_BODIES];
    int ground_active[RD_BODIES*RD_WORLD_POINTS][2], ground_active_n;
    int self_active[RD_BODIES*(RD_BODIES-1)/2][2], self_active_n;
    float cur_fric_floor, cur_fric_wall;
} RdSim;

/* bone_a, bone_b, mass kg, self-collision capsule radius, legacy
 * bone-end radii / half width (kept for diagnostics; world and ground
 * contacts use the measured envelope tracks below, never these), and
 * effective length for inertia. Masses: standard segment fractions
 * of ~78 kg. Self-collision radius is deliberately NOT inflated with
 * the visual envelope: clothing compresses against the own body, and
 * feeding contact size into rd_self_overlap would fight every joint. */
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
/* ---- visual-envelope contact tracks ---------------------------------
 * Derived numbers only, from skinned retail mesh vertices of typical
 * skeleton-1 soldiers in the solver seed frames (no retail data in
 * this repo). A track is n spheres from t0 to t1 along a_local ->
 * b_local (t may leave 0..1), radius and local offset lerped. The
 * centreline carries the limb; offset tracks carry what a round
 * capsule cannot: trouser front/back depth (shin mesh y -13..+12 cm
 * against x +-9), trunk sides without the old 6-10 cm of invisible
 * pelvis/shoulder width, chest mesh 18 cm below its 9 cm bone segment,
 * face/helmet, glove curl, and a boot whose heel is 6 cm behind the
 * ankle while the toe marker sits below the sole and past the toe tip
 * (offset centres, not a fat sphere on that marker). Deliberately not
 * zero-uncovered: typical residual mesh outside this envelope is
 * ~0.2-1.2 cm arms/hands, 0.7-2.3 legs/boots, 1.8 head, 2.1-2.4
 * pelvis/spine -- clothing compression, where exact cover would float
 * every diagonal. Backpacks/coat skirts/pouches are NOT sized for (a
 * generic capsule covering a 19-27 cm pack floats normal soldiers on
 * their backs) and no weapon capsule is guessed: weapon identity and
 * attachment are unproven in the seams. Joints, anchors, masses and
 * self-collision are unchanged. Counts: 241 points in all, 27 at most
 * (shin); triangle AABBs are cached at install so the denser set does
 * not also pay a min/max recompute per point per candidate. */
typedef struct RdContactTrack {
    int n; float t0, t1, r0, r1, o0[3], o1[3];
} RdContactTrack;
#define RD_TRACKS_MAX 3
static const RdContactTrack rd_contact_tracks[10][RD_TRACKS_MAX] = {
    /* pelvis */ { {5,-.35f,1.10f,.155f,.145f,{0,0,0},{0,0,0}},
                   {4,-.10f,1.00f,.105f,.105f,{-.12f,0,0},{-.12f,0,0}},
                   {4,-.10f,1.00f,.105f,.105f,{ .12f,0,0},{ .12f,0,0}} },
    /* spine */  { {8,0,1,.155f,.155f,{0,0,0},{0,0,0}},
                   {6,.15f,.85f,.11f,.11f,{-.14f,0,0},{-.14f,0,0}},
                   {6,.15f,.85f,.11f,.11f,{ .14f,0,0},{ .14f,0,0}} },
    /* chest */  { {5,-1.30f,.70f,.135f,.095f,{0,0,0},{0,0,0}},
                   {4,-1.00f,.30f,.10f,.10f,{-.14f,0,0},{-.14f,0,0}},
                   {4,-1.00f,.30f,.10f,.10f,{ .14f,0,0},{ .14f,0,0}} },
    /* head */   { {5,0,.72f,.12f,.105f,{0,0,0},{0,0,0}},
                   {3,.12f,.48f,.095f,.095f,{0,.05f,0},{0,.05f,0}},
                   {3,.12f,.48f,.09f,.09f,{0,-.05f,0},{0,-.05f,0}} },
    /* upper arm */ { {6,.05f,.95f,.09f,.085f,{0,0,0},{0,0,0}},
                   {4,.25f,.85f,.075f,.075f,{0,-.04f,0},{0,-.03f,0}},
                   {0,0,0,0,0,{0,0,0},{0,0,0}} },
    /* forearm */ { {6,.02f,.97f,.08f,.07f,{0,0,0},{0,0,0}},
                   {0,0,0,0,0,{0,0,0},{0,0,0}},
                   {0,0,0,0,0,{0,0,0},{0,0,0}} },
    /* hand */   { {5,0,1.05f,.065f,.065f,{0,0,0},{0,0,0}},
                   {3,.40f,.88f,.055f,.055f,{0,.04f,0},{0,.04f,0}},
                   {3,.40f,.88f,.055f,.055f,{0,-.04f,0},{0,-.04f,0}} },
    /* thigh */  { {9,.04f,.96f,.11f,.10f,{0,0,0},{0,0,0}},
                   {8,.12f,.88f,.08f,.08f,{0,.06f,0},{0,.06f,0}},
                   {8,.12f,.88f,.08f,.08f,{0,-.06f,0},{0,-.06f,0}} },
    /* shin */   { {9,.02f,.94f,.105f,.095f,{0,0,0},{0,0,0}},
                   {9,.10f,.88f,.075f,.075f,{0,.06f,0},{0,.06f,0}},
                   {9,.10f,.88f,.075f,.075f,{0,-.06f,0},{0,-.06f,0}} },
    /* foot: heel behind the ankle, toe inset and raised off the
     * below-sole marker; three spans of one boot profile */
                 { {4,-.12f,.08f,.07f,.08f,{0,0,-.03f},{0,0,-.01f}},
                   {5,.16f,.58f,.078f,.066f,{0,0,-.004f},{0,0,.022f}},
                   {4,.66f,.84f,.062f,.05f,{0,0,.027f},{0,0,.035f}} },
};
static const int rd_body_track[RD_BODIES] =
    { 0,1,2,3, 4,5,6, 4,5,6, 7,8,9, 7,8,9 };
/* One envelope sphere at parameter u (0..1) of one track, body-local.
 * Shared by the contact samples, the penetration metrics (which also
 * read the midpoints) and host tests (which read the tracks densely,
 * as continuous capsules). */
static inline void rd_contact_track_sphere(const RdBody *b, int track,
                                           float u, RdVec *local,
                                           float *radius)
{
    const RdContactTrack *t =
        &rd_contact_tracks[rd_body_track[b->index]][track];
    float f = t->t0 + (t->t1 - t->t0) * u;
    *local = rd_add(b->a_local,
                    rd_scale(rd_sub(b->b_local, b->a_local), f));
    local->x += t->o0[0] + (t->o1[0] - t->o0[0]) * u;
    local->y += t->o0[1] + (t->o1[1] - t->o0[1]) * u;
    local->z += t->o0[2] + (t->o1[2] - t->o0[2]) * u;
    *radius = t->r0 + (t->r1 - t->r0) * u + b->margin;
}

/* Contact sample k of a body: the envelope tracks in order, stable
 * identity per body (the side cache and budgets rely on it). Ground,
 * generic colliders and triangles all use this one set -- the old
 * ground path read segment endpoints only, so a calf/mid-thigh bulge
 * had no ground point at all. */
static int rd_world_point(const RdBody *b, int k, RdVec *r, float *radius)
{
    if (k < 0 || k >= b->n_contact_pts) return 0;
    *r = rd_qrot(b->q, b->contact_local[k]);
    *radius = b->contact_r[k] + b->margin;
    return 1;
}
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
    RdTriMesh *mesh = s->tri_mesh;   /* attachment survives re-seed */
    memset(s, 0, sizeof(*s));
    s->tri_mesh = mesh;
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
        b->seg_len = rd_len(rd_sub(b->b_local, b->a_local));
        b->index = i;
        {   const RdContactTrack *tr = rd_contact_tracks[rd_body_track[i]];
            for (int t = 0; t < RD_TRACKS_MAX; t++)
                for (int k = 0; k < tr[t].n; k++) {
                    int n = b->n_contact_pts++;
                    rd_contact_track_sphere(b, t,
                        tr[t].n > 1 ? (float)k / (float)(tr[t].n - 1) : 0.0f,
                        &b->contact_local[n], &b->contact_r[n]);
                    float reach = rd_len(b->contact_local[n]) + b->contact_r[n];
                    if (reach > b->contact_reach) b->contact_reach = reach;
                } }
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
    for (int i = 0; i < RD_JOINTS; i++) { s->j[i].crumple_rel = s->j[i].seed_rel;
        s->j[i].crumple_drv = rd_v(0,0,0); }
    s->ground_on = 1;
    s->crumple_t0 = 0.08f; s->crumple_t1 = 0.92f; s->support_end = 1.25f;
    s->world_last_id = -1; s->tri_last_id = -1;
    s->last_pen.worst = s->last_pen.ground = -1.0f;
    s->last_pen.triangle = s->last_pen.world = -1.0f;
    s->last_pen.body = s->last_pen.tri_id = -1;
    s->invalid = 0;
    s->bad.reason = RD_OK;
    return 1;
}

/* Latched-plane height, host-only arithmetic so host tests can prove
 * the gates. node_g is the caller's node-derived plane (node z - 0.97
 * in integration); toe/ankle are the snapshot bone heights. Nothing
 * in the repo proves node z is terrain+0.97 rather than the animated
 * pelvis -- in the second world a crouch puts the plane ~40-60 cm too
 * low. So: a clamped RAISE only, from planted feet, which is a no-op
 * in the first world. The toe marker was measured 1.7-2.4 cm BELOW
 * the boot sole (envelope measurement; an earlier +3 cm assumption is
 * superseded), hence sole = lower toe + 2 cm. Never lower from feet
 * (stairs/slope lower foot), never fit a slope through ankles+toes
 * (the ankle sits above and behind the toe and manufactures a false
 * 15-20 degree slope), never take the lower toe of a moving soldier
 * (running flight). Tradeoff, stated: a stationary snapshot whose
 * feet are genuinely 7-75 cm above the surface floats by that much
 * instead of sinking; the caller logs sole_minus_node in cm for every
 * sim, which also settles which node-z world the game is in. Slopes
 * are NOT fixed by this: the plane is still infinite and horizontal,
 * uphill limbs still sink tan(slope) x distance until terrain
 * triangles get their own pass. */
static inline double rd_planted_ground(double node_g, const double toe[2],
                                       const double ank[2],
                                       double horiz_speed,
                                       int *planted_out, double *sole_out)
{
    double toe_lo = toe[0] < toe[1] ? toe[0] : toe[1];
    double toe_hi = toe[0] > toe[1] ? toe[0] : toe[1];
    double ank_lo = ank[0] < ank[1] ? ank[0] : ank[1];
    double sole = toe_lo + 0.02;
    int planted = isfinite(node_g + toe_lo + toe_hi + ank_lo + horiz_speed)
               && horiz_speed < 0.5
               && toe_hi - toe_lo <= 0.30
               && ank_lo - toe_lo > -0.05 && ank_lo - toe_lo < 0.20;
    if (planted_out) *planted_out = planted;
    if (sole_out) *sole_out = sole;
    if (planted && sole > node_g + 0.06 && sole <= node_g + 0.75)
        return sole;
    return node_g;
}

/* ---- stage-2 death profile / impulse ------------------------------- */
#define RD_HEAVY_SPEED 6.0f       /* full overkill damage-class speed */
static inline float rd_smooth(float a, float b, float t)
{
    float u = rd_clampf((t - a) / (b - a), 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}
/* Caller's tracked horizontal speed -> stationary factor. */
static inline float rd_stationary_from_speed(float mps)
{
    if (!isfinite(mps)) return 0.0f;
    return 1.0f - rd_smooth(0.25f, 1.2f, fabsf(mps));
}
/* A full heavy hit overrides the crumple entirely (rd_impulse fades
 * it out by overkill blend e=0.6): measured, even 12% of the
 * planted-foot anchor is an external spring to the death spot that
 * reels a 6 m/s toss back to under a metre. */
/* Damage-class mapping (NOT weapon identification: no weapon id or
 * per-weapon damage is proven in the guest seams). ratio is the
 * killing Damage delta / MaxHealth. ratio<=1 is a restrained
 * 0.8..2.0 m/s normal hit. Only if the guest actually preserves
 * overkill (ratio>1; it may clamp Damage at Max, in which case this
 * never fires) does a continuous overkill factor e, full at ratio
 * 2.5, blend toward the heavy whole-body distribution at 2.0..6.0
 * m/s. Hard cap 6.0 here; rd_impulse re-caps. */
static inline float rd_damage_class(float ratio, int *cls_out, float *e_out)
{
    /* REACTION TUNING: no cliff at ratio=1. Measured before: r=1.00
     * gave chest 1.19 m/s with crumple, r=1.05 gave 3.66 m/s + 0.97
     * lift with crumple off -- any slightly-overkill one-shot kill
     * (rifle/sniper headshot, not just Jackhammer; no weapon is
     * identified) read as a heavy toss. Normal is now 0.8..2.0 m/s
     * and overkill blends continuously, full only at ratio 2.5. */
    float r = isfinite(ratio) ? rd_clampf(ratio, 0.0f, 4.0f) : 0.0f;
    float e = rd_clampf((r - 1.0f) / 1.5f, 0.0f, 1.0f);
    *e_out = e;
    if (r <= 1.0f) { *cls_out = RD_IMPULSE_NORMAL; return 0.8f + 1.2f * r; }
    *cls_out = RD_IMPULSE_HEAVY;
    return 2.0f + 4.0f * e;
}
static inline float rd_eff_stationary(const RdSim *s)
{
    /* REACTION: rd_impulse fades s->stationary by overkill blend. */
    return s->stationary;
}
/* Set after rd_init(), before rd_add_velocity()/rd_impulse().
 * variant_seed: any stable per-soldier value (e.g. node address); it
 * picks the leading leg, a +-12% schedule jitter and trunk twist so
 * stationary deaths are not clones. Deterministic for host tests.
 *
 * The crumple is a target POSE, not slow motion: gravity is untouched.
 * Knees/hips flex toward an asymmetric squat-collapse target on a
 * ~0.9 s schedule while eccentric (braking) motor strength and joint
 * damping hold the legs near that schedule and the planted feet
 * resist sliding; trunk tone lasts longer than leg tone, arms keep
 * the weak stage-1 flop. Support is fully gone by support_end
 * (~1.25 s), after which it is an ordinary limp ragdoll. Targets are
 * seed-relative rotation-vector deltas clamped inside each joint's
 * (seed-widened) anatomical limits, so a posed seed crumples from
 * where it died and never through a limit. */
static inline void rd_set_death_profile(RdSim *s, float stationary,
                                 int impulse_class, unsigned variant_seed)
{
    s->stationary = isfinite(stationary) ? rd_clampf(stationary, 0.0f, 1.0f) : 0.0f;
    s->impulse_class = impulse_class;
    s->variant = variant_seed * 2654435761u + 2246822519u;
    unsigned v = s->variant;
    float jitter = 0.88f + 0.24f * (float)((v >> 8) & 0xFFu) / 255.0f;
    s->crumple_t0 = 0.08f;
    s->crumple_t1 = 0.92f * jitter;
    s->support_end = 1.25f * jitter;
    int lead_left = (v & 1u) != 0;
    float twist = ((v >> 16) & 1u) ? 9.0f : -9.0f;
    /* Rotation-vector deltas, degrees, by joint index. Lead leg
     * buckles deeper; that asymmetry is what stops the symmetric
     * squat/statue read and tips the heap over as support fades. */
    float d[RD_JOINTS][3];
    memset(d, 0, sizeof(d));
    d[0][0] = -16.0f; d[0][2] = twist;          /* lumbar fwd + twist */
    d[1][0] = -12.0f;                            /* thoracic */
    d[2][0] =   8.0f;                            /* neck: head lags */
    for (int side = 0; side < 2; side++) {
        int hip = side ? 12 : 9, knee = side ? 13 : 10, ank = side ? 14 : 11;
        int lead = (side == 0) == (lead_left != 0);
        d[hip][0]  = lead ? 62.0f : 46.0f;
        d[hip][1]  = side ? -10.0f : 10.0f;      /* knees splay a little */
        d[knee][0] = lead ? -92.0f : -74.0f;
        d[ank][0]  = -12.0f;
    }
    for (int i = 0; i < RD_JOINTS; i++) {
        RdJoint *j = &s->j[i];
        RdVec rv = rd_rv_near_box(rd_rv_of(j->seed_rel), j->lo, j->hi);
        float t[3] = { rv.x + d[i][0]*RD_DEG, rv.y + d[i][1]*RD_DEG,
                       rv.z + d[i][2]*RD_DEG };
        for (int k = 0; k < 3; k++) t[k] = rd_clampf(t[k], j->lo[k], j->hi[k]);
        j->crumple_rel = rd_qfrom_rv(rd_v(t[0], t[1], t[2]));
        j->crumple_drv = rd_rv_of(rd_qmul(j->crumple_rel, rd_qinv(j->seed_rel)));
    }
}

/* Capped hit impulse: mostly chest/pelvis, some whole body, so the
 * corpse tips and folds instead of translating like a crate. Speed is
 * a velocity delta in m/s, already capped by the caller and re-capped
 * here. No body-part claim is made anywhere upstream.
 * Stage 2: a NORMAL hit on a stationary soldier is restrained (up to
 * 62% less at stationary=1) so the crumple, not the bullet, does the
 * work; a HEAVY hit (caller passes ~RD_HEAVY_SPEED) drives the whole
 * body, adds a modest lift, and is capped at 7.5 m/s -- far enough
 * to toss several metres, inside the solver's 12 m range gate and
 * 12 m/s body cap. Default profile (stationary=0, NORMAL) is the
 * stage-1 impulse bit for bit. */
static void rd_impulse(RdSim *s, RdVec dir, float speed)
{
    dir = rd_norm(dir);
    if (rd_len(dir) < 0.5f || !isfinite(speed) || speed <= 0.0f ||
        s->impulse_class == RD_IMPULSE_NONE) return;
    s->hit_dir = dir;
    /* REACTION TUNING, one continuous distribution. e=0 is the old
     * normal shape (chest-led, stationary-restrained); e=1 is a
     * controlled whole-body toss: whole 0.88 (was 0.95), chest extra
     * 0.15 (was 0.35, i.e. chest ~1.03x speed not 1.30x), head 0.12,
     * pelvis 0.10, lift 0.24x (was 0.30x; less and ground grip,
     * vn<=0.8, eats the toss -- measured). e is derived from the
     * rd_damage_class speed (2..6 m/s), so direct HEAVY calls at
     * RD_HEAVY_SPEED still get the full toss and no API changes.
     * Crumple/planted feet fade out by e=0.6 (the anchor reels a real
     * toss back), not instantly at ratio 1.0. */
    float e = 0.0f;
    if (s->impulse_class == RD_IMPULSE_HEAVY) {
        speed = rd_clampf(speed, 0.0f, 7.5f);
        e = rd_clampf((speed - 2.0f) / 4.0f, 0.0f, 1.0f);
    } else {
        speed = rd_clampf(speed, 0.0f, 3.0f);
    }
    float stat = s->stationary;
    speed *= 1.0f - 0.62f * stat * (1.0f - e) * (1.0f - e);
    for (int i = 0; i < RD_BODIES; i++)
        s->b[i].vel = rd_add(s->b[i].vel,
            rd_add(rd_scale(dir, speed * (0.35f + 0.53f * e)),
                   rd_v(0, 0, speed * 0.24f * e)));
    s->b[2].vel = rd_add(s->b[2].vel, rd_scale(dir, speed * (0.85f - 0.70f * e)));
    s->b[3].vel = rd_add(s->b[3].vel, rd_scale(dir, speed * (0.55f - 0.43f * e)));
    s->b[0].vel = rd_add(s->b[0].vel, rd_scale(dir, speed * (0.25f - 0.15f * e)));
    s->stationary = stat * (1.0f - rd_smooth(0.0f, 0.6f, e));
    s->sleeping = 0; s->quiet_for = 0.0f; s->pen_refuse_for = 0.0f;
}
static inline void rd_impulse_ex(RdSim *s, RdVec dir, float speed, int impulse_class)
{
    s->impulse_class = impulse_class;
    rd_impulse(s, dir, speed);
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
/* rd_project for a known unit normal (every contact): no sqrt. */
static void rd_project_n(RdBody *b, RdVec r, RdVec n, float dist)
{
    float w = rd_w(b, r, n);
    if (w < 1e-12f) return;
    rd_move(b, r, rd_scale(n, dist / w));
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
     * Stage 2 stationary: legs/trunk instead track the buckling
     * target on its schedule with eccentric (braking) strength --
     * strong while the target is still near standing, so gravity
     * cannot outrun the schedule, gone by support_end. This is
     * muscle braking a collapse, not reduced gravity and not a
     * kinematic pose: contacts, limits and the hit still win where
     * they conflict, and arms keep the weak stage-1 flop. */
    if (tone_step > 0.0f) {
        RdQuat target = j->seed_rel;
        float step = tone_step;
        float eff = rd_eff_stationary(s);
        int ji = (int)(j - s->j);
        if (eff > 0.01f && s->cur_h > 0.0f && (ji < 3 || ji >= 9)) {
            int trunk = ji < 3;
            float delay = trunk ? 0.28f : 0.0f;
            float u = rd_smooth(s->crumple_t0 + delay,
                                s->crumple_t1 + delay, s->time) * eff;
            RdVec drv = j->crumple_drv;
            target = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(drv, u)), j->seed_rel));
            float env = 1.0f - rd_smooth(s->crumple_t1 - 0.10f + delay,
                                         s->support_end + delay, s->time);
            float gain = 2.4f * s->tone + eff * env * (trunk ? 14.0f : 20.0f);
            step = 1.0f - expf(-gain * s->cur_h);
        }
        rel = rd_qnorm(rd_qmul(rd_qinv(p->q), c->q));
        RdVec err = rd_qrot(p->q, rd_rv_of(rd_qmul(target, rd_qinv(rel))));
        if (rd_len(err) > 1e-6f) {
            c->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, step*wc/(wp+wc))), c->q));
            p->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(err, -step*wp/(wp+wc))), p->q));
        }
    }
}

/* Planted-foot friction anchor, stationary only: a standing man's
 * boots do not skate while his knees buckle. Horizontal only, only
 * feet seeded near the ground, fading out with the leg support so
 * the heap can still topple and settle. Without it the reduced hit
 * plus strong leg motors translate the whole body instead of
 * folding it over its feet. */
static void rd_solve_planted_feet(RdSim *s, float h)
{
    float eff = rd_eff_stationary(s);
    if (eff <= 0.01f) return;
    float env = 1.0f - rd_smooth(s->crumple_t1 - 0.20f, s->support_end, s->time);
    if (env <= 0.0f) return;
    float frac = 1.0f - expf(-22.0f * eff * env * h);
    static const int feet[2] = { 12, 15 };
    for (int i = 0; i < 2; i++) {
        RdBody *b = &s->b[feet[i]];
        if (b->seed_pos.z > 0.30f) continue;   /* was not planted */
        b->pos.x += (b->seed_pos.x - b->pos.x) * frac;
        b->pos.y += (b->seed_pos.y - b->pos.y) * frac;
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
/* 0.30, not the old 0.5: the measured boot seeds ~2 cm into a correct
 * plane in an aim pose, and at 0.5 m/s the foot centre moved 38 mm at
 * 1.24 m/s in the first step (lever arm); 0.30 reads 18 mm / 0.55 m/s
 * and still clears a 5 cm wall overlap in well under a second. */
/* REACTION TUNING: 0.075, measured on the integrated solver. The
 * 241-point envelope seeds ~2.5 cm into a correct plane; at 0.30
 * the PBD velocity readback plus joint/tone stacking amplified the
 * budget ~4x -- pelvis 1.34 m/s upward in step 1, +12 cm, 9.5 cm
 * airborne with NO hit. 0.10 fixed that at the old 32 substeps
 * (+2 cm) but the 22-substep solver amplifies it again (+6 cm,
 * peak pelvis 1.095 from a 1.037 seed, first-step |v| 0.83); at
 * 0.075 the no-hit peak is 1.081 and typical normal 1.073, sleep
 * penetration still 0.0 cm (the sleep sweep is the backstop for
 * deep overlaps). 0.07 and below failed the sloped-roof sink case
 * (1.45 cm at 0.07, head caught on the finite quad); 0.075 passes
 * every host suite with the moving-momentum bar at 1.83 m. */
#define RD_RECOVERY_MPS 0.075f
#endif
static float rd_ground_pen(const RdSim *s, const RdBody *b, int k, RdVec *r_out)
{
    RdVec r; float radius;
    if (!rd_world_point(b, k, &r, &radius)) return -1e9f;
    if (r_out) *r_out = r;
    return s->ground_z + radius - (b->pos.z + r.z);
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

/* ---- stage-2 world colliders --------------------------------------- */
/* Absolute metres (double) -> local sim frame. Integration MUST run
 * guest points through this (or equivalent double subtraction):
 * colliders built in absolute float32 at z ~42581 m would re-import
 * the PR #40 ulp bug through the back door. */
static inline RdVec rd_from_world_d(const RdSim *s, const double w[3])
{
    return rd_v((float)(w[0] - (double)s->frame.x),
                (float)(w[1] - (double)s->frame.y),
                (float)(w[2] - (double)s->frame.z));
}
static inline RdCollider rd_world_plane(RdVec n, RdVec point, int id)
{
    RdCollider c; memset(&c, 0, sizeof(c));
    c.type = RD_WORLD_PLANE; c.id = id; c.friction = -1.0f;
    c.n = rd_norm(n); c.d = rd_dot(c.n, point); c.q = rd_qident();
    return c;
}
static inline RdCollider rd_world_box(RdVec centre, RdVec half, RdQuat q, int id)
{
    RdCollider c; memset(&c, 0, sizeof(c));
    c.type = RD_WORLD_BOX; c.id = id; c.friction = -1.0f;
    c.centre = centre; c.half = half; c.q = rd_qnorm(q);
    return c;
}
static inline RdCollider rd_world_aabb(RdVec lo, RdVec hi, int id)
{
    return rd_world_box(rd_scale(rd_add(lo, hi), 0.5f),
                        rd_scale(rd_sub(hi, lo), 0.5f), rd_qident(), id);
}
static inline RdCollider rd_world_sphere(RdVec centre, float radius, int id)
{
    RdCollider c; memset(&c, 0, sizeof(c));
    c.type = RD_WORLD_SPHERE; c.id = id; c.friction = -1.0f;
    c.centre = centre; c.radius = radius; c.q = rd_qident();
    return c;
}
/* The latched plane is off only while an installed source (generic
 * colliders and/or triangles) replaces it, so the two installs
 * compose in either order and clearing one cannot resurrect an
 * invisible floor under the other. With no triangles this is the
 * stage-2 behaviour exactly. */
static inline void rd_ground_recompute(RdSim *s)
{
    s->ground_on = !(s->world_replace || s->tri_replace);
    if (!s->ground_on) {
        float m = 1e9f;
        if (s->world_replace) m = s->colliders_min_z;
        if (s->tri_replace && s->tri_min_z < m) m = s->tri_min_z;
        s->world_min_z = m < 1e8f ? m : s->ground_z;
    } else s->world_min_z = s->ground_z;
}
/* Install/replace the static collider list (local frame). May be
 * called after rd_init() and again between rd_step() calls if the
 * integration refreshes a cache around a travelling corpse; contact
 * budgets are rebuilt every substep, so a refreshed list cannot
 * inherit stale penetration allowances. replace_ground=1 disables
 * the latched plane -- required for slopes/stairs/drops, where the
 * latched plane would be an invisible floor -- and the below-ground
 * validation then uses the lowest collider instead. With no valid
 * colliders the latched plane always stays (fail closed). Invalid
 * entries are skipped, never clamped into something else. Returns
 * the number accepted. */
static inline int rd_set_world(RdSim *s, const RdCollider *cols, int n, int replace_ground)
{
    s->world_n = 0; s->world_replace = 0; s->colliders_min_z = s->ground_z; s->cache_valid = 0;
    if (!cols || n <= 0) { rd_ground_recompute(s); return 0; }
    if (n > RD_WORLD_MAX) n = RD_WORLD_MAX;
    float min_z = 1e9f;
    for (int i = 0; i < n; i++) {
        RdCollider c = cols[i];
        if (c.type == RD_WORLD_PLANE) {
            c.n = rd_norm(c.n);
            if (rd_len(c.n) < 0.5f || !isfinite(c.d)) continue;
            c.bound_r = 1e9f;
            if (fabsf(c.n.z) > 0.5f) {
                float z = c.d / c.n.z;   /* z at local origin */
                if (z < min_z) min_z = z - 2.0f;  /* slope falls away */
            }
        } else if (c.type == RD_WORLD_BOX) {
            if (!rd_finite_v(c.centre) || !rd_finite_v(c.half) ||
                c.half.x < 0.02f || c.half.y < 0.02f || c.half.z < 0.02f ||
                c.half.x > 30.0f || c.half.y > 30.0f || c.half.z > 30.0f) continue;
            c.q = rd_qnorm(c.q); c.bound_r = rd_len(c.half);
            if (c.centre.z - c.bound_r < min_z) min_z = c.centre.z - c.bound_r;
        } else if (c.type == RD_WORLD_SPHERE) {
            if (!rd_finite_v(c.centre) || !(c.radius > 0.02f) || c.radius > 10.0f) continue;
            c.bound_r = c.radius;
            if (c.centre.z - c.radius < min_z) min_z = c.centre.z - c.radius;
        } else continue;
        s->world[s->world_n++] = c;
    }
    if (s->world_n > 0 && replace_ground) {
        s->world_replace = 1;
        s->colliders_min_z = min_z < 1e8f ? min_z : s->ground_z;
    }
    rd_ground_recompute(s);
    return s->world_n;
}
static inline void rd_clear_world(RdSim *s)
{ s->world_n = 0; s->world_replace = 0; s->world_pair_n = 0;
  rd_ground_recompute(s); }

static void rd_note_contact(RdBody *b, RdVec n, float friction)
{
    b->contact = 1;
    for (int i = 0; i < b->contact_nn; i++)
        if (rd_dot(b->contact_n[i], n) > 0.90f) return;
    if (b->contact_nn < 4) {
        b->contact_n[b->contact_nn] = n;
        b->contact_fric[b->contact_nn] = friction;
        b->contact_nn++;
    }
}
/* Uniform contact margin, metres, clamped 0..0.06. Default 0 and
 * nothing sets it: the tracks carry the measured envelope.
 * Call after rd_init();
 * budgets are rebuilt every substep, so it takes effect at once
 * (an existing overlap it creates eases out at RD_RECOVERY_MPS). */
static inline void rd_set_contact_margin(RdSim *s, float margin)
{
    s->contact_margin = isfinite(margin) ? rd_clampf(margin, 0.0f, 0.06f) : 0.0f;
    for (int i = 0; i < RD_BODIES; i++) s->b[i].margin = s->contact_margin;
    s->cache_valid = 0;
}
/* Sphere-vs-collider penetration (>0 inside) and outward normal. */
static float rd_collider_pen(const RdCollider *c, RdVec p, float radius, RdVec *n_out)
{
    if (c->type == RD_WORLD_PLANE) {
        *n_out = c->n;
        return radius - (rd_dot(c->n, p) - c->d);
    }
    if (c->type == RD_WORLD_SPHERE) {
        RdVec d = rd_sub(p, c->centre);
        float l = rd_len(d);
        *n_out = l > 1e-7f ? rd_scale(d, 1.0f/l) : rd_v(0,0,1);
        return radius + c->radius - l;
    }
    int axis_aligned = c->q.w > 0.99999f;
    RdVec l = axis_aligned ? rd_sub(p, c->centre)
                           : rd_qrot(rd_qinv(c->q), rd_sub(p, c->centre));
    RdVec cl = rd_v(rd_clampf(l.x,-c->half.x,c->half.x),
                    rd_clampf(l.y,-c->half.y,c->half.y),
                    rd_clampf(l.z,-c->half.z,c->half.z));
    RdVec d = rd_sub(l, cl);
    float dist = rd_len(d);
    if (dist > 1e-7f) {
        *n_out = axis_aligned ? rd_scale(d, 1.0f/dist)
                              : rd_qrot(c->q, rd_scale(d, 1.0f/dist));
        return radius - dist;
    }
    /* Centre inside: escape through the nearest face. Correct side
     * is guaranteed only while per-substep travel stays well under
     * the box's thinnest half-extent (see limits in rd_step note). */
    float ex = c->half.x - fabsf(l.x), ey = c->half.y - fabsf(l.y),
          ez = c->half.z - fabsf(l.z);
    RdVec n; float e;
    if (ex < ey && ex < ez)      { n = rd_v(l.x < 0 ? -1.0f : 1.0f,0,0); e = ex; }
    else if (ey < ez)            { n = rd_v(0, l.y < 0 ? -1.0f : 1.0f,0); e = ey; }
    else                         { n = rd_v(0,0, l.z < 0 ? -1.0f : 1.0f); e = ez; }
    *n_out = axis_aligned ? n : rd_qrot(c->q, n);
    return e + radius;
}
static void rd_solve_world(RdSim *s)
{
    for (int pi = 0; pi < s->world_pair_n; pi++) {
        int i = s->world_pair[pi][0], ci = s->world_pair[pi][1];
        RdBody *b = &s->b[i];
        const RdCollider *c = &s->world[ci];
        for (int k = 0; k < RD_WORLD_POINTS; k++) {
            RdVec r, n; float radius;
            if (!rd_world_point(b, k, &r, &radius)) continue;
            float pen = rd_collider_pen(c, rd_add(b->pos, r), radius, &n);
            if (pen <= 0.0f) continue;
            rd_note_contact(b, n, c->friction);
            s->contacts++; s->world_contacts++; s->world_last_id = c->id;
            if (pen > s->world_allow[i][ci][k])
                rd_project_n(b, r, n, pen - s->world_allow[i][ci][k]);
        }
    }
}
/* ---- triangle mesh: install, BVH, contacts ------------------------ */
static inline RdTriangle rd_triangle(RdVec a, RdVec b, RdVec c, int id)
{
    RdTriangle t; t.v[0] = a; t.v[1] = b; t.v[2] = c;
    t.friction = -1.0f; t.id = id; return t;
}
static inline float rd_comp(RdVec v, int axis)
{ return axis == 0 ? v.x : axis == 1 ? v.y : v.z; }
/* Closest point on a triangle (Ericson region test). *face is 1 only
 * when the closest point is interior, i.e. the centre is over the
 * face and the latched face side, not the geometric normal, must
 * decide which way is out. */
static inline RdVec rd_tri_closest(const RdTri *t, RdVec p, int *face)
{
    RdVec a = t->v[0], b = t->v[1], c = t->v[2];
    RdVec ab = rd_sub(b, a), ac = rd_sub(c, a), ap = rd_sub(p, a);
    float d1 = rd_dot(ab, ap), d2 = rd_dot(ac, ap);
    *face = 0;
    if (d1 <= 0.0f && d2 <= 0.0f) return a;
    RdVec bp = rd_sub(p, b);
    float d3 = rd_dot(ab, bp), d4 = rd_dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;
    float vc = d1*d4 - d3*d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
        return rd_add(a, rd_scale(ab, d1 / (d1 - d3)));
    RdVec cp = rd_sub(p, c);
    float d5 = rd_dot(ab, cp), d6 = rd_dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;
    float vb = d5*d2 - d1*d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
        return rd_add(a, rd_scale(ac, d2 / (d2 - d6)));
    float va = d3*d6 - d5*d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
        return rd_add(b, rd_scale(rd_sub(c, b),
                                   (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    *face = 1;
    float den = 1.0f / (va + vb + vc);
    return rd_add(a, rd_add(rd_scale(ab, vb * den), rd_scale(ac, vc * den)));
}
/* Squared distance to the triangle's AABB: an exact pre-reject
 * (never larger than the true distance), so the closest-point test
 * runs only on triangles that can actually be within reach of this
 * point, not every triangle in the body's broadphase box. */
static inline float rd_tri_aabb_d2(const RdTri *t, RdVec p)
{
    float d2 = 0.0f;
    for (int k = 0; k < 3; k++) {
        float q = rd_comp(p, k);
        float d = q < t->lo[k] ? t->lo[k] - q
                : q > t->hi[k] ? q - t->hi[k] : 0.0f;
        d2 += d * d;
    }
    return d2;
}
static inline float rd_tri_centroid(const RdSim *s, int tri, int axis)
{
    return s->tri_mesh->tri[tri].cen[axis];
}
static inline void rd_tri_sort(RdSim *s, int lo, int hi, int axis)
{
    while (hi - lo > 1) {
        float pivot = rd_tri_centroid(s, s->tri_mesh->tri_order[(lo + hi) / 2], axis);
        int i = lo, j = hi - 1;
        while (i <= j) {
            while (rd_tri_centroid(s, s->tri_mesh->tri_order[i], axis) < pivot) i++;
            while (rd_tri_centroid(s, s->tri_mesh->tri_order[j], axis) > pivot) j--;
            if (i <= j) {
                int tmp = s->tri_mesh->tri_order[i];
                s->tri_mesh->tri_order[i++] = s->tri_mesh->tri_order[j];
                s->tri_mesh->tri_order[j--] = tmp;
            }
        }
        if (j - lo < hi - i) { rd_tri_sort(s, lo, j + 1, axis); lo = i; }
        else                 { rd_tri_sort(s, i, hi, axis); hi = j + 1; }
    }
}
/* Balanced BVH by count (median split on the longest centroid axis,
 * split by count even when centroids coincide): leaves of <= 4, so
 * nodes <= triangles and RD_TRI_NODE_MAX always suffices. Built once
 * at install; a sleeping sim never touches it (rd_step returns
 * before any collision work). */
static inline int rd_tri_build(RdSim *s, int first, int count)
{
    int ni = s->tri_node_n++;
    RdTriNode *nd = &s->tri_mesh->tri_node[ni];
    float clo[3], chi[3];
    for (int k = 0; k < 3; k++) {
        nd->lo[k] = clo[k] = 1e9f; nd->hi[k] = chi[k] = -1e9f;
    }
    for (int i = first; i < first + count; i++) {
        const RdTri *t = &s->tri_mesh->tri[s->tri_mesh->tri_order[i]];
        for (int k = 0; k < 3; k++) {
            for (int v = 0; v < 3; v++) {
                float c = rd_comp(t->v[v], k);
                if (c < nd->lo[k]) nd->lo[k] = c;
                if (c > nd->hi[k]) nd->hi[k] = c;
            }
            float c = rd_tri_centroid(s, s->tri_mesh->tri_order[i], k);
            if (c < clo[k]) clo[k] = c;
            if (c > chi[k]) chi[k] = c;
        }
    }
    nd->a = first; nd->b = -1; nd->n = count;
    if (count <= 4) return ni;
    int axis = 0;
    for (int k = 1; k < 3; k++)
        if (chi[k] - clo[k] > chi[axis] - clo[axis]) axis = k;
    if (chi[axis] - clo[axis] > 1e-9f)
        rd_tri_sort(s, first, first + count, axis);
    int mid = count / 2;
    int l = rd_tri_build(s, first, mid);
    int r = rd_tri_build(s, first + mid, count - mid);
    nd = &s->tri_mesh->tri_node[ni];
    nd->a = l; nd->b = r; nd->n = 0;
    return ni;
}
static inline void rd_tri_install_begin(RdSim *s)
{
    s->tri_n = 0; s->tri_node_n = 0; s->tri_contact_n = 0; s->cache_valid = 0;
    s->tri_rejected = 0; s->tri_replace = 0; s->tri_min_z = s->ground_z;
    if (s->tri_mesh) memset(s->tri_mesh->tri_side, 0, sizeof(s->tri_mesh->tri_side));
}
static inline void rd_tri_install_add(RdSim *s, RdTriangle in)
{
    RdTri t;
    float lo[3], hi[3];
    for (int k = 0; k < 3; k++) { lo[k] = 1e9f; hi[k] = -1e9f; }
    for (int v = 0; v < 3; v++) {
        /* Local metres only: an absolute-coordinate triangle (z in
         * the tens of thousands) is rejected whole, fail closed,
         * rather than silently never colliding. */
        if (!rd_finite_v(in.v[v]) || fabsf(in.v[v].x) > 250.0f ||
            fabsf(in.v[v].y) > 250.0f || fabsf(in.v[v].z) > 250.0f) {
            s->tri_rejected++; return;
        }
        t.v[v] = in.v[v];
        for (int k = 0; k < 3; k++) {
            float c = rd_comp(in.v[v], k);
            if (c < lo[k]) lo[k] = c;
            if (c > hi[k]) hi[k] = c;
        }
    }
    RdVec cr = rd_cross(rd_sub(t.v[1], t.v[0]), rd_sub(t.v[2], t.v[0]));
    float cl = rd_len(cr);
    if (!(cl > 1e-8f) || !isfinite(cl)) { s->tri_rejected++; return; }
    for (int k = 0; k < 3; k++) { t.lo[k] = lo[k]; t.hi[k] = hi[k];
        t.cen[k] = (rd_comp(t.v[0],k)+rd_comp(t.v[1],k)+rd_comp(t.v[2],k))/3.0f; }
    t.n = rd_scale(cr, 1.0f / cl);
    t.friction = isfinite(in.friction) ? in.friction : -1.0f;
    t.id = in.id;
    float d2 = 0.0f;              /* AABB distance to the seed pelvis */
    for (int k = 0; k < 3; k++) {
        float o = rd_comp(s->origin, k);
        float d = o < lo[k] ? lo[k] - o : o > hi[k] ? o - hi[k] : 0.0f;
        d2 += d * d;
    }
    t.near_d2 = d2;
    if (s->tri_n < RD_TRI_MAX) { s->tri_mesh->tri[s->tri_n++] = t; return; }
    int far_i = 0;                /* over cap: keep the nearest set */
    for (int i = 1; i < s->tri_n; i++)
        if (s->tri_mesh->tri[i].near_d2 > s->tri_mesh->tri[far_i].near_d2) far_i = i;
    if (d2 < s->tri_mesh->tri[far_i].near_d2) s->tri_mesh->tri[far_i] = t;
    s->tri_rejected++;            /* dropped or evicted, either way */
}
static inline int rd_tri_install_finish(RdSim *s, int replace_ground)
{
    if (s->tri_n > 0) {
        float m = 1e9f;
        for (int i = 0; i < s->tri_n; i++) {
            s->tri_mesh->tri_order[i] = i;
            for (int v = 0; v < 3; v++)
                if (s->tri_mesh->tri[i].v[v].z < m) m = s->tri_mesh->tri[i].v[v].z;
        }
        s->tri_min_z = m;
        s->tri_replace = replace_ground != 0;
        rd_tri_build(s, 0, s->tri_n);
    }
    rd_ground_recompute(s);
    return s->tri_n;
}
/* Attach caller-owned triangle storage, or NULL to detach. May be
 * called before rd_init() (the attachment survives it) or between
 * steps. Changing the mesh clears any installed triangles and
 * restores the latched plane unless generic colliders replace it,
 * so a detached sleeping corpse keeps its pose and ground. */
static inline void rd_attach_tri_mesh(RdSim *s, RdTriMesh *mesh)
{
    if (s->tri_mesh == mesh) return;
    s->tri_mesh = mesh;
    rd_tri_install_begin(s);
    rd_ground_recompute(s);
}
/* Install/replace the nearby triangle mesh (local frame, see the
 * RdTriangle note). May be called after rd_init() and again between
 * rd_step() calls to refresh around a travelling corpse; a refresh
 * clears the side cache (indices changed), so a point in contact
 * re-derives its side from its centre, which the solver has kept on
 * the correct side. replace_ground=1 disables the latched plane
 * (only when the triangles provably cover the floor under the whole
 * travel; the below-ground gate then uses the lowest triangle).
 * The safer default is 0: latched ground plus triangle walls,
 * crates and roofs. No valid triangles => latched ground stays
 * unless generic colliders replace it. Returns triangles kept;
 * s->tri_rejected counts invalid plus over-cap dropped. */
static inline int rd_set_triangles(RdSim *s, const RdTriangle *tris, int n,
                                   int replace_ground)
{
    rd_tri_install_begin(s);
    if (!s->tri_mesh) { s->tri_rejected = n > 0 ? n : 0; return rd_tri_install_finish(s, 0); }
    if (tris && n > 0)
        for (int i = 0; i < n; i++) rd_tri_install_add(s, tris[i]);
    return rd_tri_install_finish(s, replace_ground);
}
/* Same, from a flat extractor buffer: 9 floats per triangle
 * (x,y,z x 3, local metres), default friction, id = triangle index. */
static inline int rd_set_triangles_xyz(RdSim *s, const float *xyz, int n,
                                       int replace_ground)
{
    rd_tri_install_begin(s);
    if (!s->tri_mesh) { s->tri_rejected = n > 0 ? n : 0; return rd_tri_install_finish(s, 0); }
    if (xyz && n > 0)
        for (int i = 0; i < n; i++) {
            const float *p = xyz + 9 * i;
            rd_tri_install_add(s, rd_triangle(rd_v(p[0], p[1], p[2]),
                                              rd_v(p[3], p[4], p[5]),
                                              rd_v(p[6], p[7], p[8]), i));
        }
    return rd_tri_install_finish(s, replace_ground);
}
static inline void rd_clear_triangles(RdSim *s)
{
    rd_tri_install_begin(s);
    rd_ground_recompute(s);
}
static inline int rd_triangle_count(const RdSim *s) { return s->tri_n; }
static inline RdTriStats rd_triangle_stats(const RdSim *s)
{
    RdTriStats r;
    r.triangles = s->tri_n; r.rejected = s->tri_rejected;
    r.nodes = s->tri_node_n; r.contacts_last_substep = s->tri_contact_n;
    r.last_id = s->tri_last_id; r.contacts = s->tri_contacts;
    r.face_contacts = s->tri_face_contacts;
    r.edge_contacts = s->tri_edge_contacts;
    r.ccd_contacts = s->tri_ccd_contacts;
    r.candidates = s->tri_candidates;
    r.broadphase_tests = s->tri_broadphase_tests;
    r.overflow = s->tri_overflow;
    r.ground_contacts = s->ground_contacts;
    r.world_contacts = s->world_contacts;
    return r;
}
/* Which side of a double-sided face is out, for one sample point.
 * Face region + a recent cache entry + centre still within capsule
 * radius (+3 cm) of the plane: the latched side wins, so a joint
 * nudging the centre across cannot flip the normal and suck the
 * limb through. Edge/vertex region, no recent entry, or a centre
 * well beyond the plane: the current sign wins (rounding an edge,
 * first approach, or a centre that must have arrived legitimately).
 * Entries refresh at every detection the point stays within reach
 * and expire 64 detections after it leaves (tri_stamp counts
 * detections since the contact cache; edge/vertex region still
 * takes the current sign, so rounding an edge re-latches). */
static inline float rd_tri_side_resolve(RdSim *s, int tri, int body, int k,
                                        int face, float d, float radius)
{
    int key = ((tri * RD_BODIES + body) * RD_WORLD_POINTS + k) + 1;
    unsigned h = ((unsigned)key * 2654435761u) >> 22;
    RdTriSide *slot = NULL, *reusable = NULL;
    for (int i = 0; i < 32; i++) {
        RdTriSide *e = &s->tri_mesh->tri_side[(h + (unsigned)i) &
                                    (RD_TRI_SIDE_SLOTS - 1)];
        if (e->key == key) { slot = e; break; }
        if (!reusable && (e->key == 0 || s->tri_stamp - e->stamp > 64u))
            reusable = e;
    }
    int have = slot && s->tri_stamp - slot->stamp <= 64u;
    if (!slot) slot = reusable ? reusable
                               : &s->tri_mesh->tri_side[h & (RD_TRI_SIDE_SLOTS - 1)];
    float sign = d > 1e-6f ? 1.0f : d < -1e-6f ? -1.0f : 0.0f;
    float side;
    if (face && have && fabsf(d) <= radius + 0.03f) side = slot->side;
    else if (sign != 0.0f) side = sign;
    else side = have ? slot->side : 1.0f;
    slot->key = key; slot->stamp = s->tri_stamp; slot->side = side;
    return side;
}
static inline int rd_tri_query(RdSim *s, const float lo[3],
                               const float hi[3], int *out, int cap)
{
    int stack[64], sp = 0, found = 0;
    if (s->tri_node_n > 0) stack[sp++] = 0;
    while (sp > 0) {
        const RdTriNode *nd = &s->tri_mesh->tri_node[stack[--sp]];
        int overlap = 1;
        for (int k = 0; k < 3; k++)
            if (nd->lo[k] > hi[k] || nd->hi[k] < lo[k]) overlap = 0;
        if (!overlap) continue;
        if (!nd->n) { stack[sp++] = nd->a; stack[sp++] = nd->b; continue; }
        for (int i = nd->a; i < nd->a + nd->n; i++) {
            int tri = s->tri_mesh->tri_order[i];
            const RdTri *t = &s->tri_mesh->tri[tri];
            s->tri_broadphase_tests++;
            int hit = 1;
            for (int k = 0; k < 3; k++)
                if (t->lo[k] > hi[k] || t->hi[k] < lo[k]) hit = 0;
            if (!hit) continue;
            if (found < cap) out[found++] = tri;
            else s->tri_overflow++;
        }
    }
    return found;
}
/* Per DETECTION (see rd_contact_budgets): BVH-query each body's
 * point AABB and keep the nearest RD_TRI_PER_POINT triangles per
 * point within radius + RD_TRI_MARGIN, with latched side and the
 * same rate-limited penetration budget as ground/world/self. The
 * 12 cm margin covers the 3 cm cache movement budget plus the
 * worst one-substep point travel plus constraint corrections. */
static inline void rd_tri_budgets(RdSim *s, float ease)
{
    s->tri_contact_n = 0;
    if (!s->tri_n || !s->tri_mesh) return;
    s->tri_stamp++;
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        RdVec pts[RD_WORLD_POINTS];
        float rad[RD_WORLD_POINTS], lo[3], hi[3];
        int valid[RD_WORLD_POINTS];
        for (int k = 0; k < 3; k++) { lo[k] = 1e9f; hi[k] = -1e9f; }
        for (int k = 0; k < RD_WORLD_POINTS; k++) {
            RdVec r;
            valid[k] = rd_world_point(b, k, &r, &rad[k]);
            pts[k] = valid[k] ? rd_add(b->pos, r) : b->pos;
            s->tri_prev_p[i][k] = pts[k];
            if (!valid[k]) continue;
            for (int a = 0; a < 3; a++) {
                float c = rd_comp(pts[k], a);
                if (c < lo[a]) lo[a] = c;
                if (c > hi[a]) hi[a] = c;
            }
        }
        for (int a = 0; a < 3; a++) { lo[a] -= 0.34f; hi[a] += 0.34f; }
        int cand[512];
        int cn = rd_tri_query(s, lo, hi, cand, 512);
        for (int k = 0; k < RD_WORLD_POINTS; k++) {
            if (!valid[k]) continue;
            int bt[RD_TRI_PER_POINT], bn = 0;
            float bc[RD_TRI_PER_POINT], bs[RD_TRI_PER_POINT],
                  bp[RD_TRI_PER_POINT];
            for (int ci = 0; ci < cn; ci++) {
                const RdTri *t = &s->tri_mesh->tri[cand[ci]];
                float reach = rad[k] + RD_TRI_MARGIN;
                if (rd_tri_aabb_d2(t, pts[k]) > reach * reach) continue;
                int face;
                RdVec cl = rd_tri_closest(t, pts[k], &face);
                float dist = rd_len(rd_sub(pts[k], cl));
                if (dist > rad[k] + RD_TRI_MARGIN) continue;
                float d = rd_dot(rd_sub(pts[k], t->v[0]), t->n);
                float side = rd_tri_side_resolve(s, cand[ci], i, k, face,
                                                 d, rad[k]);
                float pen = face ? rad[k] - side * d : rad[k] - dist;
                float clear = pen > 0.0f ? -pen : dist - rad[k];
                int ins = 0;
                while (ins < bn && bc[ins] <= clear) ins++;
                if (ins >= RD_TRI_PER_POINT) continue;
                if (bn < RD_TRI_PER_POINT) bn++;
                for (int m = bn - 1; m > ins; m--) {
                    bt[m] = bt[m-1]; bc[m] = bc[m-1];
                    bs[m] = bs[m-1]; bp[m] = bp[m-1];
                }
                bt[ins] = cand[ci]; bc[ins] = clear;
                bs[ins] = side; bp[ins] = pen;
            }
            for (int m = 0; m < bn; m++) {
                RdTriContact *c = &s->tri_mesh->tri_contact[s->tri_contact_n++];
                c->tri = bt[m]; c->body = i; c->point = k;
                c->side = bs[m];
                c->allow = bp[m] > ease ? bp[m] - ease : 0.0f;
                s->tri_candidates++;
            }
        }
    }
}
/* Sphere-sample vs double-sided triangle, solved last in each
 * constraint pass so walls get the final word over joints/self.
 * Swept first: if the centre segment from substep start crosses the
 * triangle, it is a face contact on the latched side however far
 * past the plane (or beyond the edge) the centre now reads -- this
 * is the anti-tunneling clamp. Then face (latched normal) or
 * edge/vertex (geometric normal, so limbs slide and drape round
 * crate edges instead of catching). Friction is the shared
 * per-normal model via rd_note_contact: grippy floors/roofs,
 * slippery walls a body slides down, no grip while separating. */
static inline void rd_solve_triangles(RdSim *s)
{
    for (int ci = 0; ci < s->tri_contact_n; ci++) {
        const RdTriContact *c = &s->tri_mesh->tri_contact[ci];
        RdBody *b = &s->b[c->body];
        const RdTri *t = &s->tri_mesh->tri[c->tri];
        RdVec r; float radius;
        if (!rd_world_point(b, c->point, &r, &radius)) continue;
        RdVec p = rd_add(b->pos, r);
        float d1 = c->side * rd_dot(rd_sub(p, t->v[0]), t->n);
        int ccd = 0;
        /* Swept test only when the centre is at/past the plane (the
         * only case it can fire); substep-start point recovered from
         * prev/qprev, so no per-substep point recording is needed. */
        if (d1 <= 0.0f) {
            RdVec prev = rd_add(b->prev,
                                rd_qrot(b->qprev, b->contact_local[c->point]));
            float d0 = c->side * rd_dot(rd_sub(prev, t->v[0]), t->n);
            if (d0 > 0.0f) {
            float u = d0 / (d0 - d1);
            RdVec q = rd_add(prev, rd_scale(rd_sub(p, prev), u));
            int qface;
            ccd = rd_len(rd_sub(q, rd_tri_closest(t, q, &qface))) <= 0.002f;
            }
        }
        /* d1 <= 0: centre at/past the latched plane, always solve
         * (its true distance can exceed the radius precisely when
         * the latch matters most). */
        if (!ccd && d1 > 0.0f &&
            rd_tri_aabb_d2(t, p) > radius * radius) continue;
        int face;
        RdVec cl = rd_tri_closest(t, p, &face);
        float dist = rd_len(rd_sub(p, cl));
        RdVec n; float pen; int kind;
        if (ccd) {
            kind = 2; n = rd_scale(t->n, c->side); pen = radius - d1;
        } else if (face) {
            kind = 0; n = rd_scale(t->n, c->side); pen = radius - d1;
        } else {
            kind = 1; pen = radius - dist;
            n = dist > 1e-7f ? rd_scale(rd_sub(p, cl), 1.0f / dist)
                             : rd_scale(t->n, c->side);
        }
        if (pen <= 0.0f) continue;
        rd_note_contact(b, n, t->friction);
        s->contacts++; s->tri_contacts++; s->tri_last_id = t->id;
        if (kind == 2) s->tri_ccd_contacts++;
        else if (kind == 0) s->tri_face_contacts++;
        else s->tri_edge_contacts++;
        if (pen > c->allow)
            rd_project_n(b, r, n, pen - c->allow);
    }
}
/* Full contact DETECTION. Runs only when the cache is invalid or a
 * body has moved RD_CACHE_MOVE since the last detection (see
 * rd_contact_budgets), plus the sleep depenetration sweep. This was
 * the lag: PR #43 rebuilt BVH queries and closest-point tests for
 * all 241 envelope points every one of 32 substeps (host profile:
 * ~45% of the 2048-tri step in tri budgets alone, 350 candidates/
 * substep for ~2 real triangle contacts/substep), although a point
 * moves ~1 mm in a typical substep. Margins, not hope, make the
 * cache safe: everything within RD_CACHE_MARGIN of touching is
 * listed, and the list is rebuilt after 3 cm of body movement. */
static void rd_contact_budgets_ease(RdSim *s, float ease)
{
    s->cache_valid = 1; s->cache_detections++;
    s->ground_active_n = 0; s->self_active_n = 0;
    for (int i = 0; i < RD_BODIES; i++) {
        s->cache_pos[i] = s->b[i].pos; s->cache_q[i] = s->b[i].q;
        int far = s->b[i].pos.z - s->b[i].contact_reach - s->b[i].margin
                > s->ground_z + RD_CACHE_MARGIN;
        float pen[RD_WORLD_POINTS];
        for (int k = 0; k < RD_WORLD_POINTS; k++) {
            pen[k] = far ? -1.0f : rd_ground_pen(s, &s->b[i], k, NULL);
            s->ground_allow[i][k] = pen[k] > ease ? pen[k] - ease : 0.0f;
        }
        /* Every point within the margin: pruning to near the lowest
         * point dropped penetrating points whenever another point
         * was deeper (measured, crate drape). */
        for (int k = 0; k < s->b[i].n_contact_pts; k++)
            if (pen[k] > -RD_CACHE_MARGIN) {
                s->ground_active[s->ground_active_n][0] = i;
                s->ground_active[s->ground_active_n][1] = k;
                s->ground_active_n++;
            }
    }
    for (int a = 0; a < RD_BODIES; a++)
        for (int b = a+1; b < RD_BODIES; b++) {
            RdVec o1, o2;
            if (!rd_self_pair(s, a, b)) { s->self_allow[a][b] = 0.0f; continue; }
            /* Centre reject before the segment closest-point test. */
            float reach = s->b[a].seg_len*0.5f + s->b[b].seg_len*0.5f
                        + (s->b[a].radius + s->b[b].radius) * 0.82f
                        + RD_CACHE_MARGIN;
            RdVec d = rd_sub(s->b[a].pos, s->b[b].pos);
            if (rd_dot(d, d) > reach * reach) { s->self_allow[a][b] = 0.0f; continue; }
            float ov = rd_self_overlap(s, a, b, &o1, &o2);
            s->self_allow[a][b] = ov > ease ? ov - ease : 0.0f;
            if (ov > -RD_CACHE_MARGIN) {
                s->self_active[s->self_active_n][0] = a;
                s->self_active[s->self_active_n][1] = b;
                s->self_active_n++;
            }
        }
    /* World broadphase (body centre vs collider bound + 0.48 m), then
     * the same rate-limited penetration budget as ground/self, per
     * sample point, so a soldier who died already overlapping a crate
     * eases out instead of being launched by correction/h. */
    s->world_pair_n = 0;
    for (int i = 0; i < RD_BODIES; i++)
        for (int ci = 0; ci < s->world_n; ci++) {
            const RdCollider *c = &s->world[ci];
            int near = c->type == RD_WORLD_PLANE
                ? fabsf(rd_dot(c->n, s->b[i].pos) - c->d) < 0.67f
                : rd_len(rd_sub(s->b[i].pos, c->centre)) < c->bound_r + 0.60f;
            if (!near) continue;
            s->world_pair[s->world_pair_n][0] = i;
            s->world_pair[s->world_pair_n][1] = ci;
            s->world_pair_n++; s->world_pairs++;
            for (int k = 0; k < RD_WORLD_POINTS; k++) {
                RdVec r, n; float radius;
                s->world_allow[i][ci][k] = 0.0f;
                if (!rd_world_point(&s->b[i], k, &r, &radius)) continue;
                float pen = rd_collider_pen(c, rd_add(s->b[i].pos, r), radius, &n);
                if (pen > ease) s->world_allow[i][ci][k] = pen - ease;
            }
        }
    rd_tri_budgets(s, ease);
}
static int rd_cache_stale(const RdSim *s)
{
    if (!s->cache_valid) return 1;
    for (int i = 0; i < RD_BODIES; i++) {
        const RdBody *b = &s->b[i];
        float moved = rd_len(rd_sub(b->pos, s->cache_pos[i]));
        if (moved > RD_CACHE_MOVE) return 1;
        RdQuat dq = rd_qmul(b->q, rd_qinv(s->cache_q[i]));
        float sv = sqrtf(dq.x*dq.x + dq.y*dq.y + dq.z*dq.z);
        if (moved + 2.0f * sv * (b->contact_reach + b->margin)
                > RD_CACHE_MOVE) return 1;
    }
    return 0;
}
static void rd_contact_budgets(RdSim *s, float h)
{
    float ease = RD_RECOVERY_MPS * h;
    if (rd_cache_stale(s)) { rd_contact_budgets_ease(s, ease); return; }
    /* Cached substep: re-measure the ALLOWANCES of the listed
     * contacts only (hundreds, not 241 points x BVH candidates).
     * This must stay per-substep and re-based, not decayed: a limb
     * trapped 6 cm in a crate gets allowance pen-0.3mm every substep
     * in the original and eases; a decayed-to-zero allowance fights
     * the joints at full stiffness forever and the corpse never goes
     * quiet (measured, toe-clip case). */
    for (int i = 0; i < s->ground_active_n; i++) {
        int bi = s->ground_active[i][0], k = s->ground_active[i][1];
        float pen = rd_ground_pen(s, &s->b[bi], k, NULL);
        s->ground_allow[bi][k] = pen > ease ? pen - ease : 0.0f;
    }
    for (int i = 0; i < s->self_active_n; i++) {
        int a = s->self_active[i][0], b = s->self_active[i][1];
        RdVec o1, o2;
        float ov = rd_self_overlap(s, a, b, &o1, &o2);
        s->self_allow[a][b] = ov > ease ? ov - ease : 0.0f;
    }
    for (int i = 0; i < s->world_pair_n; i++) {
        int bi = s->world_pair[i][0], ci = s->world_pair[i][1];
        for (int k = 0; k < s->b[bi].n_contact_pts; k++) {
            RdVec r, n; float radius;
            if (!rd_world_point(&s->b[bi], k, &r, &radius)) continue;
            float pen = rd_collider_pen(&s->world[ci],
                                        rd_add(s->b[bi].pos, r), radius, &n);
            s->world_allow[bi][ci][k] = pen > ease ? pen - ease : 0.0f;
        }
    }
    if (s->tri_mesh)
        for (int i = 0; i < s->tri_contact_n; i++) {
            RdTriContact *c = &s->tri_mesh->tri_contact[i];
            const RdTri *t = &s->tri_mesh->tri[c->tri];
            RdBody *b = &s->b[c->body];
            RdVec r; float radius;
            if (!rd_world_point(b, c->point, &r, &radius)) continue;
            RdVec pp = rd_add(b->pos, r);
            c->allow = 0.0f;
            float d = c->side * rd_dot(rd_sub(pp, t->v[0]), t->n);
            if (d > 0.0f && rd_tri_aabb_d2(t, pp) > radius * radius) continue;
            int face;
            float dist = rd_len(rd_sub(pp, rd_tri_closest(t, pp, &face)));
            float pen = face ? radius - d : radius - dist;
            if (pen > ease) c->allow = pen - ease;
        }
}
static void rd_solve_self(RdSim *s)
{
    for (int i = 0; i < s->self_active_n; i++) {
        int a = s->self_active[i][0], b = s->self_active[i][1];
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
    if (!s->ground_on) return;
    for (int i = 0; i < s->ground_active_n; i++) {
        int bi = s->ground_active[i][0], k = s->ground_active[i][1];
        RdBody *b = &s->b[bi];
        RdVec r;
        float pen = rd_ground_pen(s, b, k, &r);
        if (pen <= 0.0f) continue;
        rd_note_contact(b, rd_v(0,0,1), -1.0f);
        s->contacts++; s->ground_contacts++;
        if (pen > s->ground_allow[bi][k])
            rd_project_n(b, r, rd_v(0,0,1), pen - s->ground_allow[bi][k]);
    }
}

/* One contact pass, contacts as the final authority: ground, generic
 * world, triangles, then ground AGAIN. The old order ended on
 * triangles, so a triangle correction could push a limb back under
 * the latched plane (or an earlier triangle) and nothing re-checked
 * it that substep; Gauss-Seidel only guarantees the LAST constraint
 * touched. Every pass still respects the penetration budgets, so
 * repeating it cannot depenetrate faster than RD_RECOVERY_MPS or
 * manufacture energy -- it only enforces the budget more exactly
 * where constraints conflict. Contact counters are solve counts and
 * rise accordingly. */
static void rd_solve_contacts(RdSim *s)
{
    rd_solve_ground(s);
    if (!s->world_pair_n && !s->tri_contact_n) return;  /* far geometry: bit-identical */
    if (s->world_n) rd_solve_world(s);
    if (s->tri_n && s->tri_mesh) rd_solve_triangles(s);
    rd_solve_ground(s);
}

/* Dense capsule-surface penetration (see RdPenMetrics). Read-only
 * apart from the BVH broadphase counter; safe between steps, at
 * sleep, or from a log line. Bounded: 16 bodies, tracks+midpoints, one
 * BVH query per body. */
static inline RdPenMetrics rd_penetration_metrics(RdSim *s)
{
    RdPenMetrics m;
    m.worst = m.ground = m.triangle = m.world = -1.0f;
    m.body = m.ground_body = m.triangle_body = m.world_body = -1;
    m.tri_id = -1; m.contacts = 0;
    for (int i = 0; i < RD_BODIES; i++) {
        RdBody *b = &s->b[i];
        /* Tracks plus midpoints: a between-sample edge residual
         * shows up instead of reading zero at the solver samples. */
        RdVec pts[2*RD_WORLD_POINTS]; float rad[2*RD_WORLD_POINTS];
        int np = 0;
        const RdContactTrack *tr = rd_contact_tracks[rd_body_track[i]];
        for (int t = 0; t < RD_TRACKS_MAX; t++) {
            if (!tr[t].n) continue;
            int m = 2 * tr[t].n - 1;
            for (int k = 0; k < m; k++) {
                RdVec local;
                rd_contact_track_sphere(b, t,
                    m > 1 ? (float)k / (float)(m - 1) : 0.0f,
                    &local, &rad[np]);
                pts[np++] = rd_point(b, local);
            }
        }
        int cand[512], cn = 0;
        if (s->tri_n && s->tri_mesh) {
            float lo[3], hi[3];
            for (int a = 0; a < 3; a++) { lo[a] = 1e9f; hi[a] = -1e9f; }
            for (int k = 0; k < np; k++)
                for (int a = 0; a < 3; a++) {
                    float c = rd_comp(pts[k], a);
                    if (c < lo[a]) lo[a] = c;
                    if (c > hi[a]) hi[a] = c;
                }
            for (int a = 0; a < 3; a++) { lo[a] -= 0.30f; hi[a] += 0.30f; }
            cn = rd_tri_query(s, lo, hi, cand, 512);
        }
        for (int k = 0; k < np; k++) {
            float best = -1.0f;
            if (s->ground_on) {
                float pen = s->ground_z + rad[k] - pts[k].z;
                if (pen > m.ground) { m.ground = pen; m.ground_body = i; }
                if (pen > best) best = pen;
            }
            for (int ci = 0; ci < s->world_n; ci++) {
                RdVec n;
                float pen = rd_collider_pen(&s->world[ci], pts[k], rad[k], &n);
                if (pen > m.world) { m.world = pen; m.world_body = i; }
                if (pen > best) best = pen;
            }
            for (int ci = 0; ci < cn; ci++) {
                const RdTri *t = &s->tri_mesh->tri[cand[ci]];
                if (rd_tri_aabb_d2(t, pts[k]) >
                    (rad[k] + 0.05f) * (rad[k] + 0.05f)) continue;
                int face;
                float pen = rad[k] -
                    rd_len(rd_sub(pts[k], rd_tri_closest(t, pts[k], &face)));
                if (pen > m.triangle) {
                    m.triangle = pen; m.triangle_body = i; m.tri_id = t->id;
                }
                if (pen > best) best = pen;
            }
            if (best >= -0.002f) m.contacts++;
            if (best > m.worst) { m.worst = best; m.body = i; }
        }
    }
    return m;
}
/* Gentle depenetration sweep for a quiet corpse still meaningfully
 * inside something: budgets rebuilt allowing RD_RECOVERY_MPS*dt of
 * recovery this step (the old fixed 8 mm was sized for the old
 * 0.30 m/s recovery; on the integrated solver it kicked a trapped
 * foot to 1.5-2.3 rad/s next step, resetting quiet every sweep so
 * the refusal cap never accumulated and the corpse stayed awake),
 * then joints and
 * contacts alternated with contacts last, so anatomy is kept and
 * the surface still gets the final word. Run at the end of rd_step,
 * after velocity recovery, and the next substep takes prev from the
 * swept pose -- so the correction is never read back as velocity
 * and cannot launch the body. A centre deep inside closed geometry
 * has no correct side to sweep to; the sleep-refusal cap in rd_step
 * bounds how long this is tried. */
static void rd_depenetration_sweep(RdSim *s, float dt)
{
    rd_contact_budgets_ease(s, RD_RECOVERY_MPS * dt);
    for (int pass = 0; pass < 4; pass++) {
        for (int i = 0; i < RD_JOINTS; i++) rd_solve_joint(s, &s->j[i], 0.0f);
        rd_solve_self(s);
        rd_solve_contacts(s);
    }
    s->pen_sweeps++;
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

/* One fixed step (call at 30 Hz). h<=1.5625 ms, 3 joint passes,
 * contacts in the last two
 * (was a fixed 32x3+polish; see rd_step):
 * XPBD wants small substeps, not many iterations -- at the original
 * 8x6, 3 of 302 upright retail samples whipped a hand to the 12 m/s
 * cap with 20-27 mm joint gaps when a limb was trapped between a
 * limit, self-collision and the floor, and 8x12 made it worse.
 * Tone and contact friction are per-second rates, so they no longer
 * change strength with the substep count (the old per-substep 0.82 /
 * 0.86 factors and 0.010 tone step, preserved at their 240 Hz rates).
 * World tunneling limits (stated, tested): body speed is capped at
 * 12 m/s and h at 1.5625 ms, so a substep moves a centre at most
 * ~19 mm (~18 mm at the normal 30 Hz). Infinite planes cannot be
 * tunnelled positionally; boxes are safe while their thinnest
 * dimension is >= ~0.08 m (tested: 0.10 m wall at the heavy cap);
 * thinner boxes, knife edges and concave mesh detail are outside
 * the contract -- integration should fatten thin geometry or use
 * planes for walls. Triangle mesh is the exception: zero-thickness
 * double-sided faces get a latched side plus a swept centre test
 * (see the RdTriangle note), tested at the heavy cap and at the
 * 12 m/s body cap against a single-quad wall.
 * Returns 0 when validation fails: caller must hand the corpse back
 * to retail and never write this pose. */
static int rd_step(RdSim *s, float dt)
{
    if (s->invalid) return 0;
    if (s->sleeping) { s->time += dt; return 1; }
    dt = rd_clampf(dt, 0.001f, 0.05f);
    /* h <= 1.5625 ms -- the h the old fixed 32 substeps already used
     * at the largest dt (0.05 s, 12 m/s wall test included), so the
     * normal 30 Hz step runs 22 substeps, not 32, with no substep
     * larger than one the old solver was tested at. 3 joint passes
     * (joint/support stiffness needs them: 2 passes sagged the
     * crumple and dropped a crate drape), contacts in the last two,
     * no polish pass -- the next substep re-solves 1.5 ms later.
     * Host suites are the stability check (see report). */
    int sub = (int)ceilf(dt / 0.0015625f);
    if (sub < 4) sub = 4;
    if (sub > 32) sub = 32;
    const int iters = 3;
    float h = dt / (float)sub;
    s->cur_h = h;
    float vel_damp = expf(-0.12f*h), ang_damp = expf(-1.5f*h) /* REACTION was 0.6 */;
    float contact_ang = expf(-36.2f*h);
    float joint_damp = 1.0f - expf(-8.0f*h); /* REACTION was 5/s */
    s->cur_fric_floor = expf(-47.6f*h); s->cur_fric_wall = expf(-3.5f*h);
    for (int u = 0; u < sub; u++) {
        rd_contact_budgets(s, h);
        s->time += h;
        s->tone = expf(-s->time / 0.28f);       /* limp after ~0.8 s */
        for (int i = 0; i < RD_BODIES; i++) {
            RdBody *b = &s->b[i];
            b->contact = 0; b->contact_nn = 0;
            b->vel.z -= 9.81f * h;
            b->vel = rd_scale(b->vel, vel_damp);
            b->angvel = rd_scale(b->angvel, ang_damp);
            b->prev = b->pos; b->qprev = b->q;
            b->pos = rd_add(b->pos, rd_scale(b->vel, h));
            b->q = rd_qnorm(rd_qmul(rd_qfrom_rv(rd_scale(b->angvel, h)), b->q));
        }
        float tone_step = s->tone * 2.4f * h;
        if (s->tone < 0.01f && (rd_eff_stationary(s) <= 0.01f ||
                                s->time > s->support_end + 0.35f))
            tone_step = 0.0f;   /* limp: no motor arithmetic at all */
        for (int it = 0; it < iters; it++) {
            for (int i = 0; i < RD_JOINTS; i++)
                rd_solve_joint(s, &s->j[i], it == 0 ? tone_step : 0.0f);
            if (it == 0) rd_solve_planted_feet(s, h);
            if (it >= 2) rd_solve_self(s);
            if (it >= 1) rd_solve_contacts(s);
        }
        for (int i = 0; i < RD_BODIES; i++) {
            RdBody *b = &s->b[i];
            b->vel = rd_scale(rd_sub(b->pos, b->prev), 1.0f/h);
            b->angvel = rd_scale(rd_rv_of(rd_qmul(b->q, rd_qinv(b->qprev))), 1.0f/h);
            float vl = rd_len(b->vel), al = rd_len(b->angvel);
            if (vl > 12.0f) b->vel = rd_scale(b->vel, 12.0f/vl);
            /* REACTION: 12 rad/s, was 25 -- hands hit 23-25 at landing. */
            if (al > 12.0f) b->angvel = rd_scale(b->angvel, 12.0f/al);
            /* Contact friction per distinct normal: kill the
             * into-surface component, damp the tangential one --
             * grippy on floors (the stage-1 47.6/s), slippery on
             * walls (3.5/s) so a body slides down instead of
             * sticking, none at all while separating fast (a
             * heavy hit must be able to leave the ground it was
             * standing on; stage-1 friction ate the toss). */
            int gripped = 0;
            for (int ci = 0; ci < b->contact_nn; ci++) {
                RdVec n = b->contact_n[ci];
                float vn = rd_dot(b->vel, n);
                if (vn < 0.0f) b->vel = rd_sub(b->vel, rd_scale(n, vn));
                gripped = 1; /* REACTION: spin damping even separating */
                if (vn > 0.8f) continue;        /* leaving: no linear grip */
                float f = n.z > 0.5f ? s->cur_fric_floor : s->cur_fric_wall;
                if (b->contact_fric[ci] >= 0.0f)
                    f = expf(-(n.z > 0.5f ? 47.6f : 3.5f) *
                             rd_clampf(b->contact_fric[ci], 0.0f, 1.0f) * h);
                RdVec vt = rd_sub(b->vel, rd_scale(n, rd_dot(b->vel, n)));
                b->vel = rd_sub(b->vel, rd_scale(vt, 1.0f - f));
            }
            if (gripped) b->angvel = rd_scale(b->angvel, contact_ang);
        }
        /* Joint angular damping (8/s, inertia-weighted): flesh and
         * joint capsules, not free bearings. Without it a trapped
         * hand oscillates at 2-8 rad/s indefinitely and the sim
         * never sleeps (measured, retail clip 66). */
        float jd_stat = joint_damp;
        {   float eff = rd_eff_stationary(s);
            if (eff > 0.01f) {
                float env = 1.0f - rd_smooth(s->crumple_t1 - 0.10f,
                                             s->support_end, s->time);
                jd_stat = 1.0f - expf(-(8.0f + eff * env * 8.0f) * h); /* REACTION */
            } }
        for (int j = 0; j < RD_JOINTS; j++) {
            RdBody *pp = &s->b[s->j[j].parent], *cc = &s->b[s->j[j].child];
            RdVec rel = rd_sub(cc->angvel, pp->angvel);
            float wp = pp->inv_inertia, wc = cc->inv_inertia;
            float jd = (j < 3 || j >= 9) ? jd_stat : joint_damp;
            cc->angvel = rd_sub(cc->angvel, rd_scale(rel, jd*wc/(wp+wc)));
            pp->angvel = rd_add(pp->angvel, rd_scale(rel, jd*wp/(wp+wc)));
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
        if (b->pos.z < (s->ground_on ? s->ground_z : s->world_min_z) - 1.0f) {
            rd_record_invalid(s, RD_INVALID_BELOW_GROUND, i); return 0;
        }
        if (rd_len(b->vel) > fastest) fastest = rd_len(b->vel);
        if (rd_len(b->angvel) > spin) spin = rd_len(b->angvel);
    }
    if ((s->time > 0.8f && fastest < 0.09f && spin < 0.35f) ||
        (s->time > 3.5f && fastest < 0.30f && spin < 1.0f)) {
        s->quiet_for += dt;
        if (s->quiet_for > 0.5f) {
            /* Quiet is not the same as out of the geometry: the old
             * gate froze shins 1-2.8 cm inside crate edges (and,
             * for centres seeded inside a prop, far deeper) because
             * nothing ever measured penetration at sleep. Refuse
             * while the dense capsule surface is more than
             * RD_SLEEP_PEN_MAX in, sweeping gently each step. The
             * refusal is CAPPED at 2 s: a centre inside closed
             * geometry has no side to recover to, and an awake
             * corpse forever would block the max-2-awake pool and
             * burn the step budget for its whole lifetime. The cap
             * case sleeps flagged (slept_penetrated, last_pen) so
             * one log line names it instead of hiding it. */
            s->last_pen = rd_penetration_metrics(s);
            if (s->last_pen.worst > RD_SLEEP_PEN_MAX &&
                s->pen_refuse_for <= 2.0f) {
                s->pen_sleep_refusals++;
                s->pen_refuse_for += dt;
                rd_depenetration_sweep(s, dt);
            } else {
                s->slept_penetrated = s->last_pen.worst > RD_SLEEP_PEN_MAX;
                s->sleeping = 1;
                for (int i = 0; i < RD_BODIES; i++)
                    s->b[i].vel = s->b[i].angvel = rd_v(0,0,0);
            }
        }
    } else s->quiet_for = 0.0f;
    /* pen_refuse_for is CUMULATIVE, deliberately not reset by a
     * non-quiet step: a trapped limb spikes past the quiet tier for
     * a step at a time, and resetting it there made the 2 s cap
     * unreachable (measured, toe-clip awake past 14 s). A new
     * impulse resets it. */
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
