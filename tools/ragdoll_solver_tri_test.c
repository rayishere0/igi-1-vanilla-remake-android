/* Host proof for triangle-mesh collision in ragdoll_solver.h.
 *   cc -O2 -Wall -Wextra -Werror tools/ragdoll_solver_tri_test.c -lm -o /tmp/rdt && /tmp/rdt
 * Local sim frame throughout (metres, ground z=0), zero-thickness
 * double-sided triangles, no retail/game files. Prints measured
 * numbers; exit 1 on any failed bar. */
#include "../runtime/include/ragdoll_solver.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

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
static float worst_violation(const RdSim *s){
    float w=0;
    for(int j=0;j<RD_JOINTS;j++){ RdVec r=rd_joint_rv_deg(s,j); float v[3]={r.x,r.y,r.z};
        for(int k=0;k<3;k++){ float lo=s->j[j].lo[k]/RD_DEG,hi=s->j[j].hi[k]/RD_DEG;
            float d=v[k]<lo?lo-v[k]:v[k]>hi?v[k]-hi:0; if(d>w)w=d; } }
    return w; }
static float max_gap(const RdSim *s){ float m=0; for(int j=0;j<RD_JOINTS;j++){float g=rd_joint_gap(s,j); if(g>m)m=g;} return m; }

/* ---- mesh builder ---- */
static RdTriangle mesh[8192]; static int mesh_n;
static void mesh_clear(void){ mesh_n=0; }
static void tri(RdVec a,RdVec b,RdVec c){ mesh[mesh_n]=rd_triangle(a,b,c,mesh_n); mesh_n++; }
static void quad(RdVec a,RdVec b,RdVec c,RdVec d){ tri(a,b,c); tri(a,c,d); }
static void wall_y(float y,float x0,float x1,float z0,float z1){
    quad(rd_v(x0,y,z0),rd_v(x1,y,z0),rd_v(x1,y,z1),rd_v(x0,y,z1)); }
static void wall_x(float x,float y0,float y1,float z0,float z1){
    quad(rd_v(x,y0,z0),rd_v(x,y1,z0),rd_v(x,y1,z1),rd_v(x,y0,z1)); }
static void box(RdVec lo,RdVec hi){
    wall_y(lo.y,lo.x,hi.x,lo.z,hi.z); wall_y(hi.y,lo.x,hi.x,lo.z,hi.z);
    wall_x(lo.x,lo.y,hi.y,lo.z,hi.z); wall_x(hi.x,lo.y,hi.y,lo.z,hi.z);
    quad(rd_v(lo.x,lo.y,hi.z),rd_v(hi.x,lo.y,hi.z),rd_v(hi.x,hi.y,hi.z),rd_v(lo.x,hi.y,hi.z));
    quad(rd_v(lo.x,lo.y,lo.z),rd_v(hi.x,lo.y,lo.z),rd_v(hi.x,hi.y,lo.z),rd_v(lo.x,hi.y,lo.z)); }
static void doorway(float y,float open0,float open1){
    wall_y(y,-3,open0,0,3); wall_y(y,open1,3,0,3); wall_y(y,open0,open1,2.2f,3); }

typedef struct Met{
    int valid,slept; float viol,gap,maxv,sleep_t;
    float cmin[3],cmax[3];        /* segment centres, whole run */
    float pmax_y,pmin_y;          /* capsule sample points */
    float pelvis[3],head[3],final_top,viol_settled;
    float roof_min;               /* min centre dist to roof plane, over roof */
} Met;
static Met run(RdSim *s,float secs,float dt){
    Met m; memset(&m,0,sizeof(m)); m.valid=1; m.sleep_t=-1; m.roof_min=1e9f;
    for(int k=0;k<3;k++){m.cmin[k]=1e9f;m.cmax[k]=-1e9f;}
    m.pmax_y=-1e9f; m.pmin_y=1e9f;
    /* roof plane used by the roof case: z = 0.90 - 0.35*y */
    RdVec rn=rd_norm(rd_v(0,0.35f,1.0f));
    for(float t=0;t<secs;t+=dt){
        if(!rd_step(s,dt)){m.valid=0;break;}
        float v=worst_violation(s); if(v>m.viol)m.viol=v;
        float g=max_gap(s); if(g>m.gap)m.gap=g;
        for(int i=0;i<RD_BODIES;i++){
            float c[3]={s->b[i].pos.x,s->b[i].pos.y,s->b[i].pos.z};
            for(int k=0;k<3;k++){ if(c[k]<m.cmin[k])m.cmin[k]=c[k];
                                  if(c[k]>m.cmax[k])m.cmax[k]=c[k]; }
            if(rd_len(s->b[i].vel)>m.maxv)m.maxv=rd_len(s->b[i].vel);
            for(int k=0;k<RD_WORLD_POINTS;k++){ RdVec r; float rad;
                if(!rd_world_point(&s->b[i],k,&r,&rad))continue;
                float y=s->b[i].pos.y+r.y;
                if(y>m.pmax_y)m.pmax_y=y;
                if(y<m.pmin_y)m.pmin_y=y; }
            if(s->b[i].pos.y>=-1.0f&&s->b[i].pos.y<=2.0f&&
               fabsf(s->b[i].pos.x)<=2.0f){
                float d=rd_dot(rd_sub(s->b[i].pos,rd_v(0,0,0.90f)),rn);
                if(d<m.roof_min)m.roof_min=d; }
        }
        if(s->sleeping&&m.sleep_t<0)m.sleep_t=s->time;
    }
    m.slept=s->sleeping; m.viol_settled=worst_violation(s);
    m.pelvis[0]=s->b[0].pos.x;m.pelvis[1]=s->b[0].pos.y;m.pelvis[2]=s->b[0].pos.z;
    m.head[0]=s->b[3].pos.x;m.head[1]=s->b[3].pos.y;m.head[2]=s->b[3].pos.z;
    for(int i=0;i<RD_BODIES;i++) if(s->b[i].pos.z>m.final_top)m.final_top=s->b[i].pos.z;
    return m; }
static void show(const char*name,RdSim*s,Met m){
    RdTriStats t=rd_triangle_stats(s);
    printf("%-30s valid=%d slept=%d@%.2f viol=%.2f settled=%.2f gap=%.4f maxv=%.2f "
      "centre x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f] pointY[%.3f,%.3f] "
      "pelvis=(%.2f,%.2f,%.2f) head=(%.2f,%.2f,%.2f) top=%.2f "
      "tris=%d triContacts=%u (face %u edge %u ccd %u) ground=%u world=%u cand=%u ovf=%u\n",
      name,m.valid,m.slept,(double)m.sleep_t,(double)m.viol,(double)m.viol_settled,
      (double)m.gap,(double)m.maxv,(double)m.cmin[0],(double)m.cmax[0],
      (double)m.cmin[1],(double)m.cmax[1],(double)m.cmin[2],(double)m.cmax[2],
      (double)m.pmin_y,(double)m.pmax_y,
      (double)m.pelvis[0],(double)m.pelvis[1],(double)m.pelvis[2],
      (double)m.head[0],(double)m.head[1],(double)m.head[2],(double)m.final_top,
      t.triangles,t.contacts,t.face_contacts,t.edge_contacts,t.ccd_contacts,
      t.ground_contacts,t.world_contacts,t.candidates,t.overflow); }
static double now_s(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec/1e9;}
static void shift(float b[RD_BONES][3],float x,float y,float z){
    memcpy(b,STAND,sizeof(STAND));
    for(int i=0;i<RD_BONES;i++){b[i][0]+=x;b[i][1]+=y;b[i][2]+=z;} }

int main(void){
    static RdSim s; static RdTriMesh s_mesh; float bones[RD_BONES][3]; Met m;
    rd_attach_tri_mesh(&s,&s_mesh);   /* caller-owned pool storage */
    printf("sizeof RdSim=%zu bytes, sizeof RdTriMesh=%zu, RD_TRI_MAX=%d\n",
           sizeof(RdSim),sizeof(RdTriMesh),RD_TRI_MAX);
    { static RdSim bare; rd_init(&bare,STAND,0);
      mesh_clear(); wall_y(1.6f,-3,3,0,3);
      CHECK(rd_set_triangles(&bare,mesh,mesh_n,0)==0&&bare.tri_rejected==mesh_n&&bare.ground_on,
        "no mesh attached: install fails closed to latched ground"); }

    printf("== thin single-quad wall (zero thickness, double-sided) ==\n");
    mesh_clear(); wall_y(1.6f,-3,3,0,3);
    rd_init(&s,STAND,0); int acc=rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),RD_HEAVY_SPEED);
    m=run(&s,10,1.0f/30); show("heavy 6.0 into quad y1.6",&s,m);
    CHECK(acc==2&&m.valid&&m.slept&&m.cmax[1]<=1.60f&&m.pmax_y<=1.61f,
      "no segment centre crosses y=1.6 (max centre %.3f, max sample point %.3f), slides down and sleeps",
      (double)m.cmax[1],(double)m.pmax_y);
    CHECK(m.pelvis[2]<0.45f&&s.tri_contacts>0,"body ends on ground, not stuck on wall: pelvis z=%.2f",(double)m.pelvis[2]);

    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7);
    rd_add_velocity(&s,rd_v(0,2.0f,0)); rd_impulse(&s,rd_v(0,1,0),99.0f);
    m=run(&s,10,1.0f/30); show("heavy cap+run into quad",&s,m);
    CHECK(m.valid&&m.cmax[1]<=1.60f,"heavy cap (7.5) + 2 m/s run: max centre y=%.3f maxv=%.2f gap=%.4f",
      (double)m.cmax[1],(double)m.maxv,(double)m.gap);

    /* reversed winding: same wall, opposite geometric normal */
    mesh_clear(); quad(rd_v(-3,1.6f,0),rd_v(-3,1.6f,3),rd_v(3,1.6f,3),rd_v(3,1.6f,0));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
    m=run(&s,10,1.0f/30); show("heavy into reversed quad",&s,m);
    CHECK(m.valid&&m.slept&&m.cmax[1]<=1.60f,"winding ignored: max centre y=%.3f",(double)m.cmax[1]);

    /* from the other side of the same quad */
    mesh_clear(); wall_y(-1.6f,-3,3,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,-1,.05f),6);
    m=run(&s,10,1.0f/30); show("heavy into quad from -y",&s,m);
    CHECK(m.valid&&m.slept&&m.cmin[1]>=-1.60f,"back face solid: min centre y=%.3f",(double)m.cmin[1]);

    /* body cap, largest dt: 12 m/s centres, 0.05 s steps */
    mesh_clear(); wall_y(1.2f,-3,3,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    for(int i=0;i<RD_BODIES;i++) s.b[i].vel=rd_v(0,12.0f,1.0f);
    m=run(&s,10,0.05f); show("12 m/s dt=0.05 into quad",&s,m);
    CHECK(m.valid&&m.cmax[1]<=1.21f,
      "12 m/s cap at dt 0.05 (19mm centre/substep): max centre y=%.3f, ccd=%u",
      (double)m.cmax[1],s.tri_ccd_contacts);

    printf("== doorway / hollow building / corner ==\n");
    mesh_clear(); doorway(0.9f,-0.38f,0.38f);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.02f),6);
    m=run(&s,10,1.0f/30); show("heavy through doorway",&s,m);
    CHECK(m.valid&&m.pelvis[1]>0.9f,"body passes through 0.76m doorway: pelvis y=%.2f (wall 0.9)",(double)m.pelvis[1]);

    mesh_clear(); doorway(0.9f,1.0f,2.2f);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.02f),6);
    m=run(&s,10,1.0f/30); show("heavy at solid part",&s,m);
    CHECK(m.valid&&m.cmax[1]<=0.90f,"same wall, opening elsewhere: max centre y=%.3f",(double)m.cmax[1]);

    /* died standing in the doorway itself */
    mesh_clear(); doorway(0.0f,-0.38f,0.38f);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_NORMAL,1234); rd_impulse(&s,rd_v(.4f,1,.12f),2.6f);
    m=run(&s,12,1.0f/30); show("crumple in doorway",&s,m);
    CHECK(m.valid&&m.slept&&m.gap<0.02f,
      "corpse can occupy the doorway: pelvis=(%.2f,%.2f,%.2f) jamb contacts=%u",
      (double)m.pelvis[0],(double)m.pelvis[1],(double)m.pelvis[2],s.tri_contacts);

    /* hollow room, corpse inside it */
    mesh_clear();
    wall_y(1.8f,-1.8f,1.8f,0,3); wall_y(-1.8f,-1.8f,1.8f,0,3);
    wall_x(1.8f,-1.8f,1.8f,0,3); wall_x(-1.8f,-1.8f,1.8f,0,3);
    box(rd_v(.4f,.4f,0),rd_v(1.2f,1.2f,.6f));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(1,1,.05f),6);
    m=run(&s,12,1.0f/30); show("heavy inside hollow room",&s,m);
    CHECK(m.valid&&m.slept&&m.cmax[0]<=1.80f&&m.cmax[1]<=1.80f&&m.cmin[0]>=-1.80f&&m.cmin[1]>=-1.80f,
      "contained by interior faces x[%.2f,%.2f] y[%.2f,%.2f]",
      (double)m.cmin[0],(double)m.cmax[0],(double)m.cmin[1],(double)m.cmax[1]);

    mesh_clear(); wall_y(1.2f,-3,1.2f,0,3); wall_x(1.2f,-3,1.2f,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(1,1,.05f),6);
    m=run(&s,10,1.0f/30); show("heavy into tri corner",&s,m);
    CHECK(m.valid&&m.slept&&m.cmax[0]<=1.20f&&m.cmax[1]<=1.20f,
      "corner contained x<=%.3f y<=%.3f",(double)m.cmax[0],(double)m.cmax[1]);

    printf("== crate / roof / floor ==\n");
    mesh_clear(); box(rd_v(-.5f,.55f,0),rd_v(.5f,1.35f,.55f));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_impulse(&s,rd_v(0,1,.12f),2.6f);
    m=run(&s,10,1.0f/30); show("fall onto tri crate",&s,m);
    /* Envelope change: the measured body catches the crate edge
       earlier than the old thin capsule and settles supported against
       it (pelvis .38, vs .16-.20 flat) instead of sliding on top.
       Envelope-vs-solid sink for crate top/edge is asserted
       analytically in ragdoll_solver_sink_test.c; this bar only
       proves support, edge contacts and sleep. */
    CHECK(m.valid&&m.slept&&m.pelvis[2]>0.30f&&s.tri_edge_contacts>0,"supported on crate edge: pelvis z=%.2f (crate .55), edge contacts=%u",
      (double)m.pelvis[2],s.tri_edge_contacts);

    shift(bones,0,0,0.9f); mesh_clear(); box(rd_v(-.45f,-.2f,0),rd_v(.45f,.7f,.6f));
    rd_init(&s,bones,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_impulse(&s,rd_v(0,1,.1f),1.5f);
    m=run(&s,10,1.0f/30); show("drop onto tri crate",&s,m);
    CHECK(m.valid&&m.slept&&s.tri_contacts>0,"crate drop valid, contacts=%u",s.tri_contacts);

    /* heavy straight at a crate front face: not through it */
    mesh_clear(); box(rd_v(-.7f,1.2f,0),rd_v(.7f,2.0f,2.2f));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,0),6);
    m=run(&s,10,1.0f/30); show("heavy into crate front",&s,m);
    CHECK(m.valid&&m.cmax[1]<=1.21f,"tall crate front blocks heavy: max centre y=%.3f (front 1.2)",(double)m.cmax[1]);

    /* sloped roof z=0.90-0.35y, dropped on it */
    shift(bones,0,0,1.0f); mesh_clear();
    quad(rd_v(-2,-1,1.25f),rd_v(2,-1,1.25f),rd_v(2,2,0.20f),rd_v(-2,2,0.20f));
    rd_init(&s,bones,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_impulse(&s,rd_v(0,1,.1f),2.6f);
    m=run(&s,12,1.0f/30); show("sloped roof",&s,m);
    CHECK(m.valid&&m.slept&&s.tri_contacts>0&&m.roof_min>=-0.02f,
      "roof: no centre through the slope while over it (min dist %.3f m), pelvis=(%.2f,%.2f,%.2f)",
      (double)m.roof_min,(double)m.pelvis[0],(double)m.pelvis[1],(double)m.pelvis[2]);

    /* triangle floor replacing the latched plane, plus a wall */
    mesh_clear();
    quad(rd_v(-6,-6,0),rd_v(6,-6,0),rd_v(6,6,0),rd_v(-6,6,0));
    wall_y(1.6f,-3,3,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,1);
    int goff=!s.ground_on;
    rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
    m=run(&s,12,1.0f/30); show("tri floor (replace)+wall",&s,m);
    CHECK(goff&&m.valid&&m.slept&&m.cmax[1]<=1.60f&&m.cmin[2]>=-0.02f,
      "floor triangles carry the corpse: min centre z=%.3f, ground contacts=%u",
      (double)m.cmin[2],s.ground_contacts);

    printf("== crumple / initial penetration ==\n");
    mesh_clear(); wall_y(-0.35f,-3,3,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_NORMAL,1234); rd_impulse(&s,rd_v(0,-1,.12f),2.6f);
    m=run(&s,10,1.0f/30); show("stat crumple at tri wall",&s,m);
    CHECK(m.valid&&m.slept&&m.cmin[1]>=-0.35f,"crumple contained: min centre y=%.3f",(double)m.cmin[1]);

    /* died leaning into the wall behind him: chest/pelvis capsule
       overlap ~5cm, every centre on the correct side */
    mesh_clear(); wall_y(-0.10f,-3,3,0,3);
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_NORMAL,1234); rd_impulse(&s,rd_v(0,-1,.12f),1.0f);
    m=run(&s,12,1.0f/30); show("seed overlap wall y-.10",&s,m);
    CHECK(m.valid&&m.slept&&m.maxv<7.0f&&m.cmin[1]>=-0.11f,
      "seed overlap eases out, no launch: maxv=%.2f min centre y=%.3f",(double)m.maxv,(double)m.cmin[1]);

    /* beside a crate: right thigh/shin capsules overlap its side
       face by ~4cm, centres outside the box */
    mesh_clear(); box(rd_v(.16f,-.4f,0),rd_v(.9f,.4f,.45f));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_NORMAL,1234); rd_impulse(&s,rd_v(1,0,.12f),1.0f);
    m=run(&s,12,1.0f/30); show("seed overlap tri crate",&s,m);
    CHECK(m.valid&&m.slept&&m.maxv<7.0f,
      "crate overlap eases out, no launch: maxv=%.2f gap=%.4f",(double)m.maxv,(double)m.gap);
    /* toes clipping 3cm into a low crate front (retail visual mesh
       vs game collision): centres of the toe samples are inside */
    mesh_clear(); box(rd_v(-.5f,.15f,0),rd_v(.5f,.9f,.45f));
    rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
    rd_set_death_profile(&s,1,RD_IMPULSE_NORMAL,1234); rd_impulse(&s,rd_v(0,1,.12f),1.0f);
    m=run(&s,12,1.0f/30); show("toe clip 3cm into crate",&s,m);
    CHECK(m.valid&&m.slept&&m.gap<0.02f,"3cm toe clip survives: valid+sleep, gap=%.4f",(double)m.gap);

    printf("== units: swept clamp and side latch ==\n");
    { /* centre teleported across the face in one substep: the swept
         segment must clamp it back, discrete distance alone would
         read it as a contact on the far side */
      mesh_clear(); wall_y(0.20f,-3,3,0,3);
      rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
      rd_tri_budgets(&s,1.0f/960);
      s.b[2].pos.y+=0.35f;                 /* chest centre y=0.35 */
      rd_solve_triangles(&s);
      CHECK(s.tri_ccd_contacts>0&&s.b[2].pos.y<=0.21f,
        "CCD clamp: chest centre 0.35 -> %.3f (wall 0.20), ccd contacts=%u",
        (double)s.b[2].pos.y,s.tri_ccd_contacts); }
    { /* centre nudged 5mm across while in contact: latch keeps the
         old side and eases it back instead of flipping the normal */
      mesh_clear(); wall_y(0.10f,-3,3,0,3);
      rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
      rd_tri_budgets(&s,1.0f/960);         /* in contact, side latched */
      s.b[2].pos.y=0.105f;                 /* 5mm through the plane */
      float before=s.b[2].pos.y;
      for(int i=0;i<600;i++){ rd_tri_budgets(&s,1.0f/960); rd_solve_triangles(&s); }
      CHECK(s.b[2].pos.y<before&&s.b[2].pos.y<=0.10f,
        "side latch: centre 0.105 eased back to %.3f, not sucked through",
        (double)s.b[2].pos.y); }

    printf("== install API / caps / fail-closed ==\n");
    { float xyz[]={-3,1.6f,0, 3,1.6f,0, 3,1.6f,3,  -3,1.6f,0, 3,1.6f,3, -3,1.6f,3};
      rd_init(&s,STAND,0); acc=rd_set_triangles_xyz(&s,xyz,2,0);
      rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
      m=run(&s,10,1.0f/30); show("xyz wall",&s,m);
      CHECK(acc==2&&m.valid&&m.cmax[1]<=1.60f,"flat xyz buffer wall holds: max y=%.3f",(double)m.cmax[1]); }
    { mesh_clear();
      tri(rd_v(0,0,0),rd_v(1,0,0),rd_v(2,0,0));                 /* degenerate */
      tri(rd_v(NAN,0,0),rd_v(1,0,0),rd_v(0,0,1));               /* NaN */
      tri(rd_v(0,1,42581.65f),rd_v(1,1,42581.65f),rd_v(0,1,42584.65f)); /* absolute */
      rd_init(&s,STAND,0); acc=rd_set_triangles(&s,mesh,mesh_n,1);
      CHECK(acc==0&&s.tri_rejected==3&&s.ground_on==1,
        "degenerate/NaN/absolute rejected, latched ground stays (rejected=%d)",s.tri_rejected); }
    { /* over cap: 3000 far triangles first, the wall last */
      mesh_clear();
      for(int i=0;i<3000;i++){ float x=8.0f+(i%60)*0.3f, y=-9.0f+(i/60)*0.3f;
          tri(rd_v(x,y,0),rd_v(x+.2f,y,0),rd_v(x,y,1)); }
      wall_y(1.6f,-3,3,0,3);
      rd_init(&s,STAND,0); acc=rd_set_triangles(&s,mesh,mesh_n,0);
      rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
      m=run(&s,10,1.0f/30); show("over-cap, wall supplied last",&s,m);
      CHECK(acc==RD_TRI_MAX&&m.valid&&m.cmax[1]<=1.60f,
        "cap %d keeps nearest: wall still holds (rejected=%d)",acc,s.tri_rejected); }
    { /* refresh mid-flight */
      rd_init(&s,STAND,0); rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7);
      rd_impulse(&s,rd_v(0,1,.05f),6);
      for(int i=0;i<6;i++) rd_step(&s,1.0f/30);
      mesh_clear(); wall_y(2.2f,-3,3,0,3); rd_set_triangles(&s,mesh,mesh_n,0);
      m=run(&s,10,1.0f/30); show("tri refresh mid-flight",&s,m);
      CHECK(m.valid&&m.cmax[1]<=2.20f,"refreshed wall honoured: max y=%.3f",(double)m.cmax[1]); }
    { /* device coordinates, wall converted in double */
      float w[RD_BONES][3];
      for(int i=0;i<RD_BONES;i++){w[i][0]=(float)(30000.25+STAND[i][0]);
        w[i][1]=(float)(-20000.75+STAND[i][1]);w[i][2]=(float)(42581.65+STAND[i][2]);}
      rd_init(&s,w,42581.65f);
      double a[3]={30000.25-3,-20000.75+1.6,42581.65}, b[3]={30000.25+3,-20000.75+1.6,42581.65};
      double c[3]={30000.25+3,-20000.75+1.6,42581.65+3}, d[3]={30000.25-3,-20000.75+1.6,42581.65+3};
      mesh_clear(); quad(rd_from_world_d(&s,a),rd_from_world_d(&s,b),
                         rd_from_world_d(&s,c),rd_from_world_d(&s,d));
      rd_set_triangles(&s,mesh,mesh_n,0);
      rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
      m=run(&s,10,1.0f/30); show("device coords tri wall",&s,m);
      CHECK(m.valid&&m.slept&&m.cmax[1]<=1.61f&&s.ground_z==0,
        "local frame preserved at z=42581.65: max y=%.3f",(double)m.cmax[1]); }
    { /* generic colliders and triangles together, either order */
      mesh_clear(); wall_y(1.6f,-3,3,0,3);
      rd_init(&s,STAND,0);
      RdCollider cols[]={rd_world_aabb(rd_v(-.5f,.55f,0),rd_v(.5f,1.35f,.55f),5)};
      rd_set_triangles(&s,mesh,mesh_n,0); rd_set_world(&s,cols,1,0);
      rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
      m=run(&s,12,1.0f/30); show("tri wall + box crate",&s,m);
      CHECK(m.valid&&m.cmax[1]<=1.60f&&s.tri_contacts>0&&s.world_contacts>0,
        "both sources collide: tri=%u world=%u ground=%u",
        s.tri_contacts,s.world_contacts,s.ground_contacts); }

    printf("== open ground regression / sleeping ==\n");
    { static RdSim a,b; static RdTriMesh b_mesh; rd_attach_tri_mesh(&b,&b_mesh);
      rd_init(&a,STAND,0); rd_set_death_profile(&a,1,0,1234);
      rd_impulse(&a,rd_v(0,1,.12f),2.6f); Met ma=run(&a,10,1.0f/30);
      mesh_clear(); wall_y(20.0f,-3,3,0,3); wall_x(-15.0f,-3,3,0,3);
      rd_init(&b,STAND,0); rd_set_triangles(&b,mesh,mesh_n,0);
      rd_set_death_profile(&b,1,0,1234);
      rd_impulse(&b,rd_v(0,1,.12f),2.6f); Met mb=run(&b,10,1.0f/30);
      show("open ground, no tris",&a,ma); show("open ground, far tris",&b,mb);
      int same=1;
      for(int i=0;i<RD_BODIES;i++)
          if(memcmp(&a.b[i].pos,&b.b[i].pos,sizeof(RdVec))||
             memcmp(&a.b[i].q,&b.b[i].q,sizeof(RdQuat))) same=0;
      CHECK(same&&b.tri_contacts==0&&ma.slept&&mb.slept,
        "far triangles change nothing: poses bit-identical, tri contacts=0");
      /* sleeping: no collision work, pose frozen outside the wall */
      mesh_clear(); wall_y(1.6f,-3,3,0,3);
      rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
      rd_set_death_profile(&s,1,RD_IMPULSE_HEAVY,7); rd_impulse(&s,rd_v(0,1,.05f),6);
      m=run(&s,10,1.0f/30);
      RdTriStats t0=rd_triangle_stats(&s); RdVec p0=s.b[0].pos;
      double tstart=now_s();
      for(int i=0;i<3000;i++) rd_step(&s,1.0f/30);
      double el=now_s()-tstart;
      RdTriStats t1=rd_triangle_stats(&s);
      CHECK(s.sleeping&&t1.contacts==t0.contacts&&t1.candidates==t0.candidates&&
            !memcmp(&p0,&s.b[0].pos,sizeof(p0))&&m.cmax[1]<=1.60f,
        "sleeping cheap+frozen: 3000 steps %.3f ms total, no new contacts, settled y=%.3f",
        el*1000.0,(double)s.b[0].pos.y); }

    printf("== randomised hollow room ==\n");
    { unsigned rng=31337; int valid=0,slept=0,contained=0; float wv=0,wg=0;
      for(int i=0;i<24;i++){ float u[4];
        for(int k=0;k<4;k++){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;u[k]=(float)(rng&0xFFFFFF)/16777216.0f;}
        mesh_clear();
        wall_y(1.8f,-1.8f,1.8f,0,3); wall_y(-1.8f,-1.8f,1.8f,0,3);
        wall_x(1.8f,-1.8f,1.8f,0,3); wall_x(-1.8f,-1.8f,1.8f,0,3);
        box(rd_v(.4f,.4f,0),rd_v(1.2f,1.2f,.6f));
        rd_init(&s,STAND,0); rd_set_triangles(&s,mesh,mesh_n,0);
        int heavy=u[2]>0.7f;
        rd_set_death_profile(&s,u[3],heavy?1:0,500+i*104729);
        float ang=u[0]*6.2831853f;
        rd_impulse(&s,rd_v(cosf(ang),sinf(ang),.08f),heavy?6.0f:0.8f+u[1]*1.8f);
        Met mm=run(&s,12,1.0f/30); valid+=mm.valid; slept+=mm.slept;
        contained+=mm.cmax[0]<=1.81f&&mm.cmin[0]>=-1.81f&&mm.cmax[1]<=1.81f&&mm.cmin[1]>=-1.81f;
        if(mm.viol>wv)wv=mm.viol;
        if(mm.gap>wg)wg=mm.gap; }
      CHECK(valid==24&&contained==24&&wv<8,
        "24 room falls (normal/heavy): valid=%d/24 slept=%d/24 contained=%d/24 viol<=%.2f gap<=%.4f",
        valid,slept,contained,(double)wv,(double)wg); }

    printf("== performance (host, shared CPU, -O2; relative only) ==\n");
    /* One complete enclosure at two tessellations: floor 8x8m,
       front wall y=1.6, back and side walls, all within 4m.
       512 tris = 256 quads; 2048 = every division doubled
       (front-wall tiles 0.25m, floor 0.5m -- far denser than
       2000-era retail geometry). Same shape, same trajectory
       class: heavy into the front wall, down onto the tri floor.
       Awake steps only (45 x 30 reps, re-seeded before sleep);
       install+BVH timed separately. */
    for(int mode=0;mode<3;mode++){
        int want=mode==0?0:mode==1?512:2048;
        int u=mode==2?2:1;
        mesh_clear();
        if(want){
            for(int i=0;i<8*u;i++) for(int j=0;j<8*u;j++){   /* floor */
                float x=-4+8.0f*i/(8*u), y=-4+8.0f*j/(8*u), d=8.0f/(8*u);
                quad(rd_v(x,y,0),rd_v(x+d,y,0),rd_v(x+d,y+d,0),rd_v(x,y+d,0)); }
            for(int i=0;i<16*u;i++) for(int j=0;j<6*u;j++){  /* front */
                float x=-4+8.0f*i/(16*u), z=3.0f*j/(6*u);
                wall_y(1.6f,x,x+8.0f/(16*u),z,z+3.0f/(6*u)); }
            for(int i=0;i<8*u;i++) for(int j=0;j<3*u;j++){   /* back */
                float x=-4+8.0f*i/(8*u), z=3.0f*j/(3*u);
                wall_y(-4.0f,x,x+8.0f/(8*u),z,z+3.0f/(3*u)); }
            for(int w=0;w<2;w++) for(int i=0;i<12*u;i++) for(int j=0;j<3*u;j++){
                float y=-4+8.0f*i/(12*u), z=3.0f*j/(3*u);
                wall_x(w?4.0f:-4.0f,y,y+8.0f/(12*u),z,z+3.0f/(3*u)); }
        }
        double step_t=0,install_t=0; int steps=0,allvalid=1;
        unsigned cand=0,tests=0,contacts=0,det=0;
        for(int rep=0;rep<30;rep++){
            rd_init(&s,STAND,0);
            double i0=now_s(); if(want) rd_set_triangles(&s,mesh,mesh_n,0); install_t+=now_s()-i0;
            rd_set_death_profile(&s,0,RD_IMPULSE_HEAVY,rep);
            rd_impulse(&s,rd_v(0,1,.05f),6);
            double t0=now_s();
            for(int i=0;i<45;i++){ if(!rd_step(&s,1.0f/30)) allvalid=0; steps++; }
            step_t+=now_s()-t0;
            cand+=s.tri_candidates; tests+=s.tri_broadphase_tests; contacts+=s.tri_contacts; det+=s.cache_detections; }
        /* candidate/test counters are per cache detection now. */
        printf("perf tris=%d: %.3f ms/step awake (30Hz), install+BVH %.2f ms, "
          "candidates/step=%.1f broadphase tri tests/step=%.1f tri contacts/step=%.0f cache detections/step=%.1f\n",
          want,step_t*1000.0/steps,install_t*1000.0/30,
          steps?(double)cand/steps:0,steps?(double)tests/steps:0,
          steps?(double)contacts/steps:0,steps?(double)det/steps:0);
        if(want) CHECK(allvalid&&s.tri_n==want&&mesh_n==want,
          "perf scene %d tris installed, 30 reps valid",want);
    }
    printf(fails?"%d FAILURES\n":"all checks passed\n",fails);
    return fails!=0;
}
