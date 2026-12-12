/* Host proof for runtime/include/ragdoll_solver.h.
 *   cc -O2 -Wall -Wextra -I runtime/include tools/ragdoll_solver_test.c -lm -o /tmp/rd && /tmp/rd
 * Standing skeleton-1 proportions (metres, +X right +Y forward +Z up,
 * root 0.974, thigh 0.437, shin 0.444, upper arm 0.26, forearm 0.23).
 * Prints measured numbers; exit 1 on any failed bar. */
#include "ragdoll_solver.h"
#include <stdio.h>
#include <stdlib.h>

static const float STAND[RD_BONES][3] = {
    {0,0,.974f},{0,0,1.10f},{0,0,1.25f},{0,0,1.40f},{0,0,1.52f},
    {0,.02f,1.72f},{0,.03f,1.58f},{0,.09f,1.56f},
    {-.21f,0,1.47f},{-.23f,0,1.21f},{-.24f,.01f,.98f},{-.24f,.01f,.90f},
    {-.24f,.01f,.83f},{-.24f,.01f,.78f},
    {.21f,0,1.47f},{.23f,0,1.21f},{.24f,.01f,.98f},{.24f,.01f,.90f},
    {.24f,.01f,.83f},{.24f,.01f,.78f},
    {.05f,.25f,1.15f},{.05f,.55f,1.18f},{.05f,.75f,1.18f},
    {-.10f,0,.95f},{-.11f,0,.513f},{-.11f,-.02f,.07f},{-.11f,.08f,.04f},
    {-.11f,.18f,.03f},
    {.10f,0,.95f},{.11f,0,.513f},{.11f,-.02f,.07f},{.11f,.08f,.04f},
    {.11f,.18f,.03f},
};
static int fails;
#define CHECK(cond, ...) do { printf("%s ", (cond) ? "ok  " : "FAIL"); \
    printf(__VA_ARGS__); putchar('\n'); if (!(cond)) fails++; } while (0)

/* Worst limit violation in degrees, and which joint/axis. */
static float worst_violation(const RdSim *s, int *wj)
{
    float w = 0; *wj = -1;
    for (int j = 0; j < RD_JOINTS; j++) {
        RdVec r = rd_joint_rv_deg(s, j);
        float v[3] = { r.x, r.y, r.z };
        for (int k = 0; k < 3; k++) {
            float lo = s->j[j].lo[k]/RD_DEG, hi = s->j[j].hi[k]/RD_DEG;
            float d = v[k] < lo ? lo-v[k] : v[k] > hi ? v[k]-hi : 0.0f;
            if (d > w) { w = d; *wj = j; }
        }
    }
    return w;
}
static float max_gap(const RdSim *s)
{ float m=0; for (int j=0;j<RD_JOINTS;j++){float g=rd_joint_gap(s,j); if(g>m)m=g;} return m; }
static float min_point_z(const RdSim *s)
{
    float m = 1e9f;
    for (int i=0;i<RD_BODIES;i++){
        float a=rd_point(&s->b[i],s->b[i].a_local).z-s->b[i].radius;
        float b=rd_point(&s->b[i],s->b[i].b_local).z-s->b[i].radius;
        if (a<m) m=a;
        if (b<m) m=b;
    }
    return m;
}

typedef struct Run { float viol, gap, low, top; int wj, slept, valid; float sleep_t; } Run;
static Run run_fall_b(const float bones[RD_BONES][3], RdVec dir, float speed, RdVec vel, float secs, RdSim *out)
{
    RdSim s; Run r = {0,0,1e9f,0,-1,0,1,-1};
    if (!rd_init(&s, bones, 0.0f)) { r.valid = 0; if (out) *out = s; return r; }
    rd_add_velocity(&s, vel);
    rd_impulse(&s, dir, speed);
    for (float t = 0; t < secs; t += 1.0f/30.0f) {
        if (!rd_step(&s, 1.0f/30.0f)) { r.valid = 0; break; }
        int wj; float v = worst_violation(&s, &wj);
        if (v > r.viol) { r.viol = v; r.wj = wj; }
        if (max_gap(&s) > r.gap) r.gap = max_gap(&s);
        if (min_point_z(&s) < r.low) r.low = min_point_z(&s);
        if (s.sleeping && r.sleep_t < 0) r.sleep_t = s.time;
    }
    r.slept = s.sleeping;
    for (int i=0;i<RD_BODIES;i++) if (s.b[i].pos.z > r.top) r.top = s.b[i].pos.z;
    if (out) *out = s;
    return r;
}

static Run run_fall(RdVec dir, float speed, RdVec vel, float secs, RdSim *out)
{ return run_fall_b(STAND, dir, speed, vel, secs, out); }

int main(void)
{
    RdSim s;
    CHECK(rd_init(&s, STAND, 0.0f), "seed accepted");
    float id = 0;
    for (int i = 0; i < RD_BONES; i++) {
        RdVec p = rd_v(STAND[i][0], STAND[i][1], STAND[i][2]);
        float d = rd_len(rd_sub(rd_body_map(&s.b[rd_bone_body[i]], p), p));
        if (d > id) id = d;
    }
    CHECK(id < 1e-5f, "seed identity: max mapped-bone error %.2e m, joint gap %.2e m",
          (double)id, (double)max_gap(&s));
    int wj; float v0 = worst_violation(&s, &wj);
    printf("     standing seed limit violation %.2f deg (%s)\n",
           (double)v0, wj>=0 ? s.j[wj].name : "none");

    /* Forced-limit unit tests: wrench one joint far past its anatomy,
     * solve that joint alone, read back the rotation vector. */
    struct { int j; RdVec rv; const char *what; } forced[] = {
        {10, { 80, 40, 40}, "l_knee hyperextend+abduct+twist"},
        { 4, {-80,-40,-40}, "l_elbow hyperextend+abduct+twist"},
        { 9, {  0,120, 90}, "l_hip abduction+twist"},
        {12, {  0, 90,-90}, "r_hip adduction+twist"},
        { 2, { -90, 60, 90}, "neck"},
        { 0, { -90, 50, 50}, "lumbar"},
    };
    for (unsigned f = 0; f < sizeof(forced)/sizeof(forced[0]); f++) {
        RdSim t; rd_init(&t, STAND, 0.0f);
        int j = forced[f].j;
        RdBody *p=&t.b[t.j[j].parent], *c=&t.b[t.j[j].child];
        c->q = rd_qnorm(rd_qmul(p->q, rd_qfrom_rv(rd_scale(forced[f].rv, RD_DEG))));
        for (int i = 0; i < 80; i++) rd_solve_joint(&t, &t.j[j], 0.0f);
        RdVec r = rd_joint_rv_deg(&t, j);
        int w; float v = worst_violation(&t, &w); (void)v;
        float lo[3],hi[3]; for(int k=0;k<3;k++){lo[k]=t.j[j].lo[k]/RD_DEG;hi[k]=t.j[j].hi[k]/RD_DEG;}
        int ok = r.x>=lo[0]-1.5f && r.x<=hi[0]+1.5f && r.y>=lo[1]-1.5f &&
                 r.y<=hi[1]+1.5f && r.z>=lo[2]-1.5f && r.z<=hi[2]+1.5f;
        CHECK(ok, "forced %s -> rv=(%.1f,%.1f,%.1f) deg, limits x[%.0f,%.0f] y[%.0f,%.0f] z[%.0f,%.0f]",
              forced[f].what,(double)r.x,(double)r.y,(double)r.z,
              (double)lo[0],(double)hi[0],(double)lo[1],(double)hi[1],(double)lo[2],(double)hi[2]);
    }

    RdSim end;
    Run r = run_fall(rd_v(0,1,.15f), 2.2f, rd_v(0,0,0), 8.0f, &end);
    CHECK(r.valid && r.slept, "flat drop fwd impulse: valid=%d slept=%d at %.2fs top=%.3fm",
          r.valid, r.slept, (double)r.sleep_t, (double)r.top);
    CHECK(r.viol < 6.0f, "  worst transient limit violation %.2f deg (%s), joint gap %.4f m, lowest capsule %.4f m",
          (double)r.viol, r.wj>=0?end.j[r.wj].name:"none", (double)r.gap, (double)r.low);
    int w2; float vend = worst_violation(&end, &w2);
    CHECK(vend < 3.0f, "  settled violation %.2f deg (%s), pelvis=(%.2f,%.2f,%.2f) head z=%.2f",
          (double)vend, w2>=0?end.j[w2].name:"none", (double)end.b[0].pos.x,
          (double)end.b[0].pos.y,(double)end.b[0].pos.z,(double)end.b[3].pos.z);
    /* Segment lengths are rigid by construction; prove the readout. */
    float lerr = 0;
    for (int i=0;i<RD_BODIES;i++){
        float a=rd_len(rd_sub(end.b[i].b_local,end.b[i].a_local));
        float b=rd_len(rd_sub(rd_point(&end.b[i],end.b[i].b_local),
                               rd_point(&end.b[i],end.b[i].a_local)));
        if (fabsf(a-b)>lerr) lerr=fabsf(a-b);
    }
    CHECK(lerr < 1e-5f, "  bone-length error %.2e m", (double)lerr);

    /* 48 randomised falls: direction, capped impulse, run velocity. */
    unsigned rng = 12345u;
    float wviol=0, wgap=0, wlow=1e9f; int slept=0, valid=0, wwj=-1;
    float settled_viol = 0;
    for (int n = 0; n < 48; n++) {
        float u[5];
        for (int k=0;k<5;k++){ rng^=rng<<13; rng^=rng>>17; rng^=rng<<5;
            u[k]=(float)(rng&0xFFFFFFu)/16777216.0f; }
        float ang = u[0]*6.2831853f;
        RdSim e;
        Run q = run_fall(rd_v(cosf(ang), sinf(ang), (u[1]-.3f)*.6f),
                         0.6f+u[2]*2.6f,
                         rd_v((u[3]-.5f)*3.0f,(u[4]-.5f)*3.0f,0), 8.0f, &e);
        valid += q.valid; slept += q.slept;
        if (q.viol>wviol){wviol=q.viol;wwj=q.wj;}
        if (q.gap>wgap)wgap=q.gap;
        if (q.low<wlow)wlow=q.low;
        int w; float sv=worst_violation(&e,&w);
        if (sv>settled_viol) settled_viol=sv;
    }
    RdSim ref; rd_init(&ref, STAND, 0.0f);
    CHECK(valid==48, "48 random falls: valid=%d/48 slept=%d/48", valid, slept);
    CHECK(wviol < 8.0f, "  worst transient violation %.2f deg (%s), worst settled %.2f deg",
          (double)wviol, wwj>=0?ref.j[wwj].name:"none", (double)settled_viol);
    CHECK(wgap < 0.03f, "  worst joint gap %.4f m, lowest capsule surface %.4f m",
          (double)wgap, (double)wlow);

    /* Impulse cap + garbage rejection. */
    RdSim t; rd_init(&t, STAND, 0.0f); rd_impulse(&t, rd_v(0,1,0), 99.0f);
    float sp = rd_len(t.b[2].vel);
    CHECK(sp <= 3.7f, "impulse cap: chest dv=%.2f m/s for 99 m/s request", (double)sp);
    float bad[RD_BONES][3]; memcpy(bad, STAND, sizeof(bad)); bad[24][1] = NAN;
    CHECK(!rd_init(&t, bad, 0.0f), "non-finite seed rejected");
    memcpy(bad, STAND, sizeof(bad)); bad[5][2] = 9.0f;
    CHECK(!rd_init(&t, bad, 0.0f), "implausible seed rejected");
    /* No impulse at all: must still collapse and sleep, not stand. */
    Run z = run_fall(rd_v(0,1,0), 0.0f, rd_v(0,0,0), 8.0f, &end);
    CHECK(z.valid && end.b[3].pos.z < 0.6f,
          "zero-impulse collapse: valid=%d slept=%d head z=%.2f pelvis z=%.2f",
          z.valid, z.slept, (double)end.b[3].pos.z, (double)end.b[0].pos.z);
    /* Posed seed: gun arms forward, elbows bent, one leg striding. */
    float posed[RD_BONES][3]; memcpy(posed, STAND, sizeof(posed));
    const float edits[][4] = {
        {9,-.22f,.12f,1.25f},{10,-.10f,.32f,1.20f},{11,-.08f,.38f,1.19f},
        {12,-.07f,.43f,1.19f},{13,-.07f,.47f,1.19f},
        {15,.22f,.10f,1.22f},{16,.08f,.28f,1.18f},{17,.07f,.34f,1.17f},
        {18,.06f,.39f,1.17f},{19,.06f,.43f,1.17f},
        {24,-.11f,.25f,.55f},{25,-.11f,.35f,.07f},{26,-.11f,.45f,.04f},
        {27,-.11f,.53f,.03f},{29,.11f,-.15f,.52f},{30,.11f,-.32f,.07f},
        {31,.11f,-.22f,.04f},{32,.11f,-.14f,.03f} };
    for (unsigned i=0;i<sizeof(edits)/sizeof(edits[0]);i++)
        for (int k=0;k<3;k++) posed[(int)edits[i][0]][k]=edits[i][k+1];
    Run q = run_fall_b(posed, rd_v(.4f,1,.1f), 2.4f, rd_v(0,1.5f,0), 8.0f, &end);
    int w3; float vq = worst_violation(&end, &w3);
    CHECK(q.valid && q.slept && vq < 3.0f,
          "posed gun/stride seed: valid=%d slept=%d transient=%.2f deg settled=%.2f deg (%s) gap=%.4f m",
          q.valid, q.slept, (double)q.viol, (double)vq,
          w3>=0?end.j[w3].name:"none", (double)q.gap);
    printf(fails ? "%d FAILURES\n" : "all checks passed\n", fails);
    return fails != 0;
}
