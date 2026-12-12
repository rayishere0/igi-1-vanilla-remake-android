/* Visual-envelope sinking suite for ragdoll_solver.h.
 *   cc -O2 -Wall -Wextra -Werror tools/ragdoll_solver_sink_test.c -lm -o /tmp/rds && /tmp/rds
 * Independent measurement: every contact TRACK is read as a continuous
 * capsule (49 parameters per track, offset front/back/side tracks
 * included) and tested ANALYTICALLY against the half-spaces / solid
 * AABBs the installed triangles represent -- never against the solver's
 * own sample spheres or its zero-thickness distance, so sampling gaps,
 * centre-inside-box and budget residue all show up. This asserts the
 * contact envelope surface, not bone centres and not the old thin
 * capsule. Residual retail mesh outside that envelope (derived
 * measurement, typical soldiers: arms/hands 0.2-1.2 cm, legs/boots
 * 0.7-2.3, head 1.8, pelvis/spine 2.1-2.4; backpacks/coats/weapon not
 * covered) is clothing compression on top of these numbers and is
 * printed separately below -- no retail files or data here.
 * pen > 0 = envelope surface inside solid (m). "float" = -worst pen
 * at rest (positive only if the whole corpse hovers).
 * Local frame, metres, ground z=0. */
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
static int fails, checks;
#define CHECK(cond, ...) do { checks++; printf("%s ", (cond)?"ok  ":"FAIL"); \
    printf(__VA_ARGS__); putchar('\n'); if(!(cond)) fails++; } while(0)

/* ---- analytic measurement world ---- */
typedef struct Solid { int kind; /*0 halfspace dot(n,p)<=d, 1 AABB*/
    RdVec n; float d; RdVec lo, hi; const char *name; } Solid;
static Solid solids[8]; static int solids_n;
static void solid_clear(void){ solids_n=0; }
static void solid_ground(void){ Solid s; memset(&s,0,sizeof s); s.kind=0;
    s.n=rd_v(0,0,-1); s.d=0; s.name="ground"; solids[solids_n++]=s; }
static void solid_half(RdVec n,float d,const char*name){ Solid s; memset(&s,0,sizeof s);
    s.kind=0; s.n=n; s.d=d; s.name=name; solids[solids_n++]=s; }
static void solid_box(RdVec lo,RdVec hi){ Solid s; memset(&s,0,sizeof s);
    s.kind=1; s.lo=lo; s.hi=hi; s.name="crate"; solids[solids_n++]=s; }
static float sphere_pen(const Solid*s,RdVec p,float r){
    if(s->kind==0) return rd_dot(s->n,p)-s->d+r;
    RdVec cl=rd_v(rd_clampf(p.x,s->lo.x,s->hi.x),rd_clampf(p.y,s->lo.y,s->hi.y),
                  rd_clampf(p.z,s->lo.z,s->hi.z));
    float dist=rd_len(rd_sub(p,cl));
    if(dist>1e-9f) return r-dist;
    float e=p.x-s->lo.x; if(s->hi.x-p.x<e)e=s->hi.x-p.x;
    if(p.y-s->lo.y<e)e=p.y-s->lo.y;
    if(s->hi.y-p.y<e)e=s->hi.y-p.y;
    if(p.z-s->lo.z<e)e=p.z-s->lo.z;
    if(s->hi.z-p.z<e)e=s->hi.z-p.z;
    return r+e; }
/* Worst continuous-track envelope penetration. */
static float measure_pen(const RdSim*s,int*body_out,int*solid_out){
    float worst=-1e9f; int wb=-1,ws=-1;
    for(int i=0;i<RD_BODIES;i++){ const RdBody*b=&s->b[i];
        const RdContactTrack*tr=rd_contact_tracks[rd_body_track[i]];
        for(int t=0;t<RD_TRACKS_MAX;t++){ if(!tr[t].n)continue;
          for(int k=0;k<=48;k++){ RdVec local; float rad;
            rd_contact_track_sphere(b,t,(float)k/48.0f,&local,&rad);
            RdVec p=rd_point(b,local);
            for(int j=0;j<solids_n;j++){ float pen=sphere_pen(&solids[j],p,rad);
                if(pen>worst){worst=pen;wb=i;ws=j;} } } } }
    if(body_out)*body_out=wb;
    if(solid_out)*solid_out=ws;
    return worst; }
static float worst_violation(const RdSim*s){ float w=0;
    for(int j=0;j<RD_JOINTS;j++){ RdVec r=rd_joint_rv_deg(s,j); float v[3]={r.x,r.y,r.z};
        for(int k=0;k<3;k++){ float lo=s->j[j].lo[k]/RD_DEG,hi=s->j[j].hi[k]/RD_DEG;
            float d=v[k]<lo?lo-v[k]:v[k]>hi?v[k]-hi:0; if(d>w)w=d; } } return w; }
static float max_gap(const RdSim*s){ float m=0;
    for(int j=0;j<RD_JOINTS;j++){float g=rd_joint_gap(s,j); if(g>m)m=g;} return m; }

/* ---- triangle mesh builder ---- */
static RdTriangle mesh[8192]; static int mesh_n;
static void mesh_clear(void){mesh_n=0;}
static void tri(RdVec a,RdVec b,RdVec c){mesh[mesh_n]=rd_triangle(a,b,c,mesh_n);mesh_n++;}
static void quad(RdVec a,RdVec b,RdVec c,RdVec d){tri(a,b,c);tri(a,c,d);}
static void wall_y(float y,float x0,float x1,float z0,float z1){
    quad(rd_v(x0,y,z0),rd_v(x1,y,z0),rd_v(x1,y,z1),rd_v(x0,y,z1));}
static void wall_x(float x,float y0,float y1,float z0,float z1){
    quad(rd_v(x,y0,z0),rd_v(x,y1,z0),rd_v(x,y1,z1),rd_v(x,y0,z1));}
static void box_tris(RdVec lo,RdVec hi){
    wall_y(lo.y,lo.x,hi.x,lo.z,hi.z); wall_y(hi.y,lo.x,hi.x,lo.z,hi.z);
    wall_x(lo.x,lo.y,hi.y,lo.z,hi.z); wall_x(hi.x,lo.y,hi.y,lo.z,hi.z);
    quad(rd_v(lo.x,lo.y,hi.z),rd_v(hi.x,lo.y,hi.z),rd_v(hi.x,hi.y,hi.z),rd_v(lo.x,hi.y,hi.z));
    quad(rd_v(lo.x,lo.y,lo.z),rd_v(hi.x,lo.y,lo.z),rd_v(hi.x,hi.y,lo.z),rd_v(lo.x,hi.y,lo.z));}

/* Pose: rotate STAND about pelvis by (ax,ay,az) degrees, then place so
 * the lowest bone is at z=drop. NOTE rd_init recentres x/y on the
 * pelvis, so sx/sy cannot offset a body vs geometry -- cases below
 * move the GEOMETRY, never the seed, for offset sweeps. */
static void pose(float b[RD_BONES][3],float ax,float ay,float az,
                 float sx,float sy,float drop){
    RdQuat q=rd_qmul(rd_qfrom_rv(rd_v(0,0,az*RD_DEG)),
             rd_qmul(rd_qfrom_rv(rd_v(0,ay*RD_DEG,0)),rd_qfrom_rv(rd_v(ax*RD_DEG,0,0))));
    RdVec pelvis=rd_v(STAND[0][0],STAND[0][1],STAND[0][2]); float minz=1e9f;
    for(int i=0;i<RD_BONES;i++){
        RdVec p=rd_qrot(q,rd_sub(rd_v(STAND[i][0],STAND[i][1],STAND[i][2]),pelvis));
        b[i][0]=p.x+sx; b[i][1]=p.y+sy; b[i][2]=p.z; if(p.z<minz)minz=p.z; }
    for(int i=0;i<RD_BONES;i++) b[i][2]+=drop-minz; }
static void stand_at(float b[RD_BONES][3],float x,float y,float z){
    memcpy(b,STAND,sizeof(STAND));
    for(int i=0;i<RD_BONES;i++){b[i][0]+=x;b[i][1]+=y;b[i][2]+=z;} }

typedef struct Res{ int valid,slept,body,solid,tbody,refusals,slept_pen;
    float pen_sleep,pen_worst,pen_after_1s,sleep_t,maxv,viol,gap,top,last_deep_t; } Res;
static Res run(RdSim*s,float secs){
    Res r; memset(&r,0,sizeof r); r.valid=1; r.sleep_t=-1; r.pen_worst=-1e9f; r.pen_after_1s=-1e9f;
    float dt=1.0f/30.0f;
    for(float t=0;t<secs;t+=dt){
        if(!rd_step(s,dt)){r.valid=0;break;}
        int bb,ss; float p=measure_pen(s,&bb,&ss);
        if(p>r.pen_worst){r.pen_worst=p;r.tbody=bb;}
        if(s->time>1.0f&&p>r.pen_after_1s)r.pen_after_1s=p;
        if(p>0.005f)r.last_deep_t=s->time;
        for(int i=0;i<RD_BODIES;i++) if(rd_len(s->b[i].vel)>r.maxv)r.maxv=rd_len(s->b[i].vel);
        if(s->sleeping&&r.sleep_t<0){r.sleep_t=s->time;break;} }
    r.slept=s->sleeping; r.pen_sleep=measure_pen(s,&r.body,&r.solid);
    r.viol=worst_violation(s); r.gap=max_gap(s);
#ifdef RD_PEN_API
    r.refusals=(int)s->pen_sleep_refusals; r.slept_pen=s->slept_penetrated;
#endif
    for(int i=0;i<RD_BODIES;i++) if(s->b[i].pos.z>r.top)r.top=s->b[i].pos.z;
    return r; }
static void show(const char*name,Res r){
    printf("%-38s valid=%d slept=%d@%.2f sink_sleep=%6.2fcm (%s/%s) worst=%6.2fcm (%s) after1s=%6.2fcm float=%6.2fcm maxv=%5.2f viol=%.2f gap=%.1fmm top=%.2f deep_until=%.2fs refusals=%d slept_pen=%d\n",
      name,r.valid,r.slept,(double)r.sleep_t,(double)(r.pen_sleep*100),
      r.body>=0?rd_body_defs[r.body].name:"-",r.solid>=0?solids[r.solid].name:"-",
      (double)(r.pen_worst*100),r.tbody>=0?rd_body_defs[r.tbody].name:"-",
      (double)(r.pen_after_1s*100),(double)(-r.pen_sleep*100),(double)r.maxv,
      (double)r.viol,(double)(r.gap*1000),(double)r.top,(double)r.last_deep_t,r.refusals,r.slept_pen); }
static double now_s(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec/1e9;}

static RdSim S; static RdTriMesh SM;
int main(void){
    float bones[RD_BONES][3]; Res r;
    rd_attach_tri_mesh(&S,&SM);
#ifdef RD_PEN_API
    printf("header: envelope+RD_PEN_API sizeof RdSim=%zu RdTriMesh=%zu\n",sizeof(RdSim),sizeof(RdTriMesh));
#else
    printf("header: ORIGINAL sizeof RdSim=%zu RdTriMesh=%zu\n",sizeof(RdSim),sizeof(RdTriMesh));
#endif

    printf("== envelope tracks / residual mesh (derived numbers) ==\n");
    printf("  residual uncovered typical: arms 0.2-0.7 hands 0.9-1.2 thigh 0.7-2.1 shin 2.2-2.3 boot 1.7-1.9 head 1.8 pelvis 2.1 spine 2.4 chest covered (cm); gear/weapon NOT covered\n");
    rd_init(&S,STAND,0);
    { int total=0; float worst_dip=0;
      for(int i=0;i<RD_BODIES;i++){ const RdBody*b=&S.b[i]; total+=b->n_contact_pts;
        const RdContactTrack*tr=rd_contact_tracks[rd_body_track[i]];
        for(int t=0;t<RD_TRACKS_MAX;t++){ if(tr[t].n<2)continue;
          RdVec l0,l1; float r0,r1;
          rd_contact_track_sphere(b,t,0,&l0,&r0);
          rd_contact_track_sphere(b,t,1.0f/(float)(tr[t].n-1),&l1,&r1);
          float half=rd_len(rd_sub(l1,l0))/2.0f, rm=(r0+r1)/2.0f;
          float allowed=rm>half?sqrtf(rm*rm-half*half):0;
          if(rm-allowed>worst_dip)worst_dip=rm-allowed; }
        printf("  %-12s contact points=%d reach=%.2fm\n",rd_body_defs[i].name,b->n_contact_pts,(double)b->contact_reach); }
      printf("  total points=%d worst first-span midway dip=%.2fcm\n",total,(double)(worst_dip*100));
      CHECK(total==241&&worst_dip<=0.006f,"dense envelope set, midway dip %.2fcm",(double)(worst_dip*100)); }
    printf("== planted-feet ground gates (G1) ==\n");
    { int pl; double sole,g;
      double toe[2]={-.02,-.01}, ank[2]={.08,.09};
      g=rd_planted_ground(0,toe,ank,0,&pl,&sole);
      CHECK(pl&&g==0.0,"flat node-correct: no-op (sole %+.0fcm)",sole*100);
      toe[0]=.40; toe[1]=.42; ank[0]=.50; ank[1]=.52;
      g=rd_planted_ground(0,toe,ank,0,&pl,&sole);
      CHECK(pl&&g>0.41&&g<0.43,"crouch/node-low: raise to sole %.2fm",g);
      g=rd_planted_ground(0,toe,ank,2.0,&pl,&sole);
      CHECK(!pl&&g==0.0,"moving: feet never move the plane");
      toe[0]=-.30; toe[1]=.10; ank[0]=-.20; ank[1]=.20;
      g=rd_planted_ground(0,toe,ank,0,&pl,&sole);
      CHECK(g==0.0,"slope/stair spread: never lowered, no slope fit");
      toe[0]=1.20; toe[1]=1.22; ank[0]=1.30; ank[1]=1.32;
      g=rd_planted_ground(0,toe,ank,0,&pl,&sole);
      CHECK(g==0.0,"airborne beyond clamp: node plane kept"); }

    printf("== flat floor: crumples, impulses, drops ==\n");
    float flat_sleep=-1e9f,flat_worst=-1e9f; int flat_ok=0,flat_n=0;
    for(int v=0;v<8;v++){
        solid_clear(); solid_ground(); mesh_clear();
        rd_init(&S,STAND,0); rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,(unsigned)(v*37+1));
        float a=(float)v*0.785398f;
        rd_impulse(&S,rd_v(cosf(a),sinf(a),0.05f),2.0f);
        r=run(&S,12); char nm[64]; snprintf(nm,sizeof nm,"crumple variant %d dir %d",v,v*45); show(nm,r);
        flat_n++; if(r.valid&&r.slept)flat_ok++;
        if(r.pen_sleep>flat_sleep)flat_sleep=r.pen_sleep;
        if(r.pen_worst>flat_worst)flat_worst=r.pen_worst; }
    struct {const char*n; float ax,ay,az,drop,vz,vy;} drops[]={
        {"drop feet-first 0.6m",0,0,0,.6f,0,0},
        {"drop prone 0.6m",88,0,0,.6f,0,0},
        {"drop supine 0.6m",-88,0,0,.6f,0,0},
        {"drop side 0.6m",0,86,0,.6f,0,0},
        {"drop hands/head-first tilt",135,0,20,.7f,0,0},
        {"drop inverted 0.7m",178,0,10,.7f,0,0},
        {"slam prone vz=-8",88,0,0,.25f,-8,0},
        {"slam supine vz=-12",-88,0,0,.25f,-12,0},
        {"slam side vz=-10 vy=4",0,86,0,.25f,-10,4},
        {"heavy flat 7.5",0,0,0,0,0,0},
    };
    for(unsigned i=0;i<sizeof(drops)/sizeof(drops[0]);i++){
        solid_clear(); solid_ground(); mesh_clear();
        if(i==9){ rd_init(&S,STAND,0); rd_set_death_profile(&S,0,RD_IMPULSE_HEAVY,7);
                  rd_add_velocity(&S,rd_v(0,.5f,0)); rd_impulse(&S,rd_v(.3f,1,.1f),99); }
        else { pose(bones,drops[i].ax,drops[i].ay,drops[i].az,0,0,drops[i].drop);
               if(!rd_init(&S,bones,0)){printf("%s INIT FAIL\n",drops[i].n);continue;}
               rd_set_death_profile(&S,0,RD_IMPULSE_NONE,3);
               for(int k=0;k<RD_BODIES;k++) S.b[k].vel=rd_v(0,drops[i].vy,drops[i].vz); }
        r=run(&S,12); show(drops[i].n,r);
        flat_n++; if(r.valid&&r.slept)flat_ok++;
        if(r.pen_sleep>flat_sleep)flat_sleep=r.pen_sleep;
        if(r.pen_worst>flat_worst)flat_worst=r.pen_worst; }
    printf("FLAT SUMMARY n=%d valid+slept=%d worst_sleep_sink=%.2fcm worst_transient=%.2fcm\n",
           flat_n,flat_ok,(double)(flat_sleep*100),(double)(flat_worst*100));

    printf("== crate top / edge / drape ==\n");
    float crate_sleep=-1e9f,crate_worst=-1e9f; int crate_ok=0,crate_n=0;
    /* drape: prone across crate front edge, several offsets so edges
     * land at different phases between solver samples */
    for(int i=0;i<6;i++){
        float ey=-0.21f+(float)i*0.07f;   /* crate front edge phase */
        RdVec lo=rd_v(-.7f,ey,0),hi=rd_v(.7f,ey+1.1f,.55f);
        solid_clear(); solid_ground(); solid_box(lo,hi);
        mesh_clear(); box_tris(lo,hi);
        pose(bones,88,0,(float)(i%3-1)*18,0,0,0.80f); /* bones clear of the envelope, not seeded in */
        if(!rd_init(&S,bones,0)){printf("drape init fail\n");continue;}
        rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
        r=run(&S,12); char nm[64]; snprintf(nm,sizeof nm,"prone drape crate edge off%d",i); show(nm,r);
        crate_n++; if(r.valid&&r.slept)crate_ok++;
        if(r.pen_sleep>crate_sleep)crate_sleep=r.pen_sleep;
        if(r.pen_worst>crate_worst)crate_worst=r.pen_worst; }
    for(int i=0;i<4;i++){
        RdVec lo=rd_v(-.55f,.35f,0),hi=rd_v(.55f,1.45f,.55f);
        solid_clear(); solid_ground(); solid_box(lo,hi);
        mesh_clear(); box_tris(lo,hi);
        rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
        if(i<2){ rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,(unsigned)(i*13+2));
                 rd_impulse(&S,rd_v(0,1,.05f),2.4f); }
        else { rd_set_death_profile(&S,0,RD_IMPULSE_HEAVY,9);
               rd_impulse(&S,rd_v(i==2?0:.4f,1,.1f),6.0f); }
        r=run(&S,12); char nm[64]; snprintf(nm,sizeof nm,"crate front case %d",i); show(nm,r);
        crate_n++; if(r.valid&&r.slept)crate_ok++;
        if(r.pen_sleep>crate_sleep)crate_sleep=r.pen_sleep;
        if(r.pen_worst>crate_worst)crate_worst=r.pen_worst; }
    /* drop flat onto crate top */
    { RdVec lo=rd_v(-1.2f,-1.2f,0),hi=rd_v(1.2f,1.2f,.55f);
      solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
      pose(bones,88,0,0,0,0,.95f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
      r=run(&S,12); show("prone drop onto crate top",r);
      crate_n++; if(r.valid&&r.slept)crate_ok++;
      if(r.pen_sleep>crate_sleep)crate_sleep=r.pen_sleep;
      if(r.pen_worst>crate_worst)crate_worst=r.pen_worst; }
    /* low narrow beam / fence rail under shins: knife-edge geometry */
    for(int i=0;i<4;i++){
        float by=0.09f+(float)i*0.07f;
        RdVec lo=rd_v(-1.5f,by,0),hi=rd_v(1.5f,by+.08f,.42f);
        solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
        pose(bones,88,0,(float)i*12,0,0,0.64f);
        if(!rd_init(&S,bones,0))continue;
        rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
        r=run(&S,12); char nm[64]; snprintf(nm,sizeof nm,"prone over low beam %d",i); show(nm,r);
        crate_n++; if(r.valid&&r.slept)crate_ok++;
        if(r.pen_sleep>crate_sleep)crate_sleep=r.pen_sleep;
        if(r.pen_worst>crate_worst)crate_worst=r.pen_worst; }
    printf("CRATE SUMMARY n=%d valid+slept=%d worst_sleep_sink=%.2fcm worst_transient=%.2fcm\n",
           crate_n,crate_ok,(double)(crate_sleep*100),(double)(crate_worst*100));

    printf("== wall / corner / heavy ==\n");
    float wall_sleep=-1e9f,wall_worst=-1e9f; int wall_ok=0,wall_n=0;
    for(int i=0;i<4;i++){
        solid_clear(); solid_ground(); solid_half(rd_v(0,1,0),1.6f,"wall");
        mesh_clear(); wall_y(1.6f,-6,6,0,3);
        rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
        rd_set_death_profile(&S,i<2?1.0f:0.0f,RD_IMPULSE_HEAVY,(unsigned)(i*7+1));
        rd_impulse(&S,rd_v((float)(i-1)*.35f,1,.08f),i==3?99.0f:6.0f);
        r=run(&S,12); char nm[64]; snprintf(nm,sizeof nm,"heavy into wall %d",i); show(nm,r);
        wall_n++; if(r.valid&&r.slept)wall_ok++;
        if(r.pen_sleep>wall_sleep)wall_sleep=r.pen_sleep;
        if(r.pen_worst>wall_worst)wall_worst=r.pen_worst; }
    /* crumple pressed against wall (seed close), corner heavy */
    { solid_clear(); solid_ground(); solid_half(rd_v(0,1,0),.22f,"wall");
      mesh_clear(); wall_y(.22f,-6,6,0,3);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,11); rd_impulse(&S,rd_v(0,1,0),2.4f);
      r=run(&S,12); show("crumple against wall y=.22",r);
      wall_n++; if(r.valid&&r.slept)wall_ok++;
      if(r.pen_sleep>wall_sleep)wall_sleep=r.pen_sleep;
      if(r.pen_worst>wall_worst)wall_worst=r.pen_worst; }
    { solid_clear(); solid_ground(); solid_half(rd_v(0,1,0),1.2f,"wallY");
      solid_half(rd_v(1,0,0),1.2f,"wallX");
      mesh_clear(); wall_y(1.2f,-6,1.2f,0,3); wall_x(1.2f,-6,1.2f,0,3);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      rd_set_death_profile(&S,0,RD_IMPULSE_HEAVY,7); rd_impulse(&S,rd_v(.8f,1,.1f),6.5f);
      r=run(&S,12); show("heavy diagonal corner",r);
      wall_n++; if(r.valid&&r.slept)wall_ok++;
      if(r.pen_sleep>wall_sleep)wall_sleep=r.pen_sleep;
      if(r.pen_worst>wall_worst)wall_worst=r.pen_worst; }
    /* narrow gap: crate front y=.30, wall behind y=-.22 (seed clear) */
    { RdVec lo=rd_v(-1,.30f,0),hi=rd_v(1,.90f,.5f);
      solid_clear(); solid_ground(); solid_box(lo,hi); solid_half(rd_v(0,-1,0),.22f,"wallB");
      mesh_clear(); box_tris(lo,hi); wall_y(-.22f,-6,6,0,3);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,4); rd_impulse(&S,rd_v(0,1,0),2.0f);
      r=run(&S,12); show("crumple narrow wall+crate gap",r);
      wall_n++; if(r.valid&&r.slept)wall_ok++;
      if(r.pen_sleep>wall_sleep)wall_sleep=r.pen_sleep;
      if(r.pen_worst>wall_worst)wall_worst=r.pen_worst; }
    printf("WALL SUMMARY n=%d valid+slept=%d worst_sleep_sink=%.2fcm worst_transient=%.2fcm\n",
           wall_n,wall_ok,(double)(wall_sleep*100),(double)(wall_worst*100));

    printf("== seed penetration / budget / sleep-while-penetrated ==\n");
    /* standing sunk 6 cm into floor */
    { solid_clear(); solid_ground(); stand_at(bones,0,0,-.06f);
      rd_init(&S,bones,0); printf("  seed pen sunk6=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,2); rd_impulse(&S,rd_v(0,1,0),1.5f);
      r=run(&S,12); show("seed sunk 6cm crumple",r);
      CHECK(r.valid&&r.slept&&r.pen_sleep<=0.012f,"seed ground overlap eases out, sink %.2fcm",(double)(r.pen_sleep*100)); }
    /* prone sunk 8 cm, no impulse: pure budget recovery */
    { solid_clear(); solid_ground(); pose(bones,88,0,0,0,0,-.02f);
      rd_init(&S,bones,0); printf("  seed pen prone-sunk=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,0,RD_IMPULSE_NONE,2);
      r=run(&S,12); show("prone seed-penetrated floor",r); }
    /* prone resting with a shin across a beam, seeded penetrated */
    { RdVec lo=rd_v(-1.5f,.30f,0),hi=rd_v(1.5f,.38f,.42f);
      solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
      pose(bones,88,0,0,0,0,.36f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0);
      printf("  seed pen beam=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,0,RD_IMPULSE_NONE,2);
      r=run(&S,12); show("EXTREME centres in beam",r); }
    /* wall overlap seed: CENTRES through a face are believed on that
     * side by design; extraction/coverage is the right layer, and the
     * sleep gate flags/refuses rather than inventing a side. Printed,
     * not asserted as fixed. */
    { solid_clear(); solid_ground(); solid_half(rd_v(0,1,0),.05f,"wall");
      mesh_clear(); wall_y(.05f,-6,6,0,3);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      printf("  seed pen wall=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,2); rd_impulse(&S,rd_v(0,-1,0),1.2f);
      r=run(&S,12); show("EXTREME centres through wall",r); }

    /* slight capsule-only wall overlap: centres on correct side */
    { solid_clear(); solid_ground(); solid_half(rd_v(0,-1,0),.10f,"wall");
      mesh_clear(); wall_y(-.10f,-6,6,0,3);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      printf("  seed pen wall-slight=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,2); rd_impulse(&S,rd_v(0,-1,0),1.2f);
      r=run(&S,12); show("seed envelope overlap wall",r);
      CHECK(r.valid&&r.slept&&r.pen_sleep<=0.012f,"seed wall overlap eases out, sink %.2fcm maxv %.2f",(double)(r.pen_sleep*100),(double)r.maxv); }
    /* seed-inside crate (extraction guard should drop it; solver limit) */
    { RdVec lo=rd_v(-1,-.05f,0),hi=rd_v(1,.55f,.5f);
      solid_clear(); solid_ground(); solid_box(lo,hi);
      mesh_clear(); box_tris(lo,hi);
      rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
      printf("  seed pen in-crate=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,4); rd_impulse(&S,rd_v(0,1,0),2.0f);
      r=run(&S,12); show("EXTREME seed inside crate",r); }

    printf("== stairs / slam edge / late install ==\n");
    { /* two steps; prone across both nosings */
      RdVec l1=rd_v(-1.2f,.0f,0),h1=rd_v(1.2f,1.6f,.22f);
      RdVec l2=rd_v(-1.2f,.45f,.22f),h2=rd_v(1.2f,1.6f,.44f);
      solid_clear(); solid_ground(); solid_box(l1,h1); solid_box(l2,h2);
      mesh_clear(); box_tris(l1,h1); box_tris(l2,h2);
      pose(bones,88,0,10,0,0,.68f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
      r=run(&S,12); show("prone across stair nosings",r); }
    { RdVec lo=rd_v(-1.5f,.16f,0),hi=rd_v(1.5f,.24f,.42f);
      solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
      pose(bones,88,0,0,0,0,.64f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
      for(int k=0;k<RD_BODIES;k++) S.b[k].vel=rd_v(0,1.5f,-8);
      r=run(&S,12); show("slam vz=-8 onto beam edge",r); }
    { /* triangles arrive on a refresh 0.5s in, body already there */
      RdVec lo=rd_v(-.6f,.35f,0),hi=rd_v(.6f,1.4f,.55f);
      solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
      rd_init(&S,STAND,0); rd_set_death_profile(&S,1,RD_IMPULSE_NORMAL,3);
      rd_impulse(&S,rd_v(0,1,0),2.4f);
      for(int k=0;k<15;k++) rd_step(&S,1.0f/30);
      printf("  pen at late install=%.2fcm\n",(double)(measure_pen(&S,NULL,NULL)*100));
      rd_set_triangles(&S,mesh,mesh_n,0);
      r=run(&S,12); show("crate installed 0.5s late",r); }

    { /* sloped static roof triangles (terrain slopes remain the
         latched plane; this is a roof, not a terrain claim) */
      float inv=1.0f/sqrtf(1.09f);
      solid_clear(); solid_ground();
      solid_half(rd_v(0,.3f*inv,-inv),-.5f*inv,"roof");
      mesh_clear();
      quad(rd_v(-2,-1,.2f),rd_v(2,-1,.2f),rd_v(2,2,1.1f),rd_v(-2,2,1.1f));
      pose(bones,88,0,8,0,0,1.0f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
      r=run(&S,12); show("prone drop sloped roof",r);
      CHECK(r.valid&&r.slept&&r.pen_sleep<=0.012f,"sloped roof envelope sink %.2fcm",(double)(r.pen_sleep*100)); }

    printf("== randomised sweep (deterministic LCG) ==\n");
    { unsigned st=12345; float ws=-1e9f,ww=-1e9f; int ok=0,n=0,pen_sleep_cases=0;
      float sum_sleep=0;
      for(int i=0;i<40;i++){
        st=st*1664525u+1013904223u; float a=(float)(st>>8)/16777216.0f;
        st=st*1664525u+1013904223u; float bb=(float)(st>>8)/16777216.0f;
        st=st*1664525u+1013904223u; float c=(float)(st>>8)/16777216.0f;
        int kind=i%4;
        solid_clear(); solid_ground(); mesh_clear();
        RdVec lo=rd_v(-.6f,.25f+a*.5f,0),hi=rd_v(.6f,1.3f+a*.5f,.35f+bb*.45f);
        if(kind==1){ solid_box(lo,hi); box_tris(lo,hi); }
        if(kind==2){ solid_half(rd_v(0,1,0),.6f+a*1.2f,"wall"); wall_y(.6f+a*1.2f,-6,6,0,3); }
        if(kind==3){ RdVec l2=rd_v(-1.5f,.2f+a*.4f,0),h2=rd_v(1.5f,.30f+a*.4f,.3f+bb*.3f);
                     solid_box(l2,h2); box_tris(l2,h2); }
        rd_init(&S,STAND,0); if(mesh_n)rd_set_triangles(&S,mesh,mesh_n,0);
        int heavy=c>.55f;
        rd_set_death_profile(&S,heavy?0.0f:1.0f,heavy?RD_IMPULSE_HEAVY:RD_IMPULSE_NORMAL,(unsigned)(i*101+7));
        rd_impulse(&S,rd_v(a-.5f,1,.1f*c),heavy?4.0f+3.0f*c:1.0f+1.6f*c);
        r=run(&S,12); n++; if(r.valid&&r.slept)ok++;
        if(r.pen_sleep>0.01f)pen_sleep_cases++;
        sum_sleep+=r.pen_sleep;
        if(r.pen_sleep>ws)ws=r.pen_sleep;
        if(r.pen_worst>ww)ww=r.pen_worst;
        if(r.pen_sleep>0.015f||!r.valid||!r.slept){ char nm[64];
            snprintf(nm,sizeof nm,"  sweep %d kind%d",i,kind); show(nm,r); } }
      printf("SWEEP n=%d valid+slept=%d worst_sleep=%.2fcm mean_sleep=%.2fcm >1cm=%d worst_transient=%.2fcm\n",
             n,ok,(double)(ws*100),(double)(sum_sleep/(float)n*100),pen_sleep_cases,(double)(ww*100));
#ifdef RD_PEN_API
      CHECK(ok==n,"sweep all valid+slept");
      CHECK(ws<=0.012f,"sweep worst sleep sink <=1.2cm (%.2f)",(double)(ws*100));
#endif
    }

#ifdef RD_PEN_API
    printf("== fixed-header bars + metrics API ==\n");
    CHECK(flat_ok==flat_n&&flat_sleep<=0.006f,"flat: all slept, sleep sink %.2fcm <=0.6cm",(double)(flat_sleep*100));
    CHECK(crate_ok==crate_n&&crate_sleep<=0.012f,"crate/edge/beam: all slept, sleep sink %.2fcm <=1.2cm",(double)(crate_sleep*100));
    CHECK(wall_ok==wall_n&&wall_sleep<=0.012f,"wall/corner: all slept, sleep sink %.2fcm <=1.2cm",(double)(wall_sleep*100));
    /* metrics agree with independent measurement on a crate drape */
    { RdVec lo=rd_v(-.7f,0,0),hi=rd_v(.7f,1.1f,.55f);
      solid_clear(); solid_ground(); solid_box(lo,hi); mesh_clear(); box_tris(lo,hi);
      pose(bones,88,0,18,0,0,.80f); rd_init(&S,bones,0);
      rd_set_triangles(&S,mesh,mesh_n,0); rd_set_death_profile(&S,0,RD_IMPULSE_NONE,5);
      r=run(&S,12);
      RdPenMetrics pm=rd_penetration_metrics(&S);
      printf("  metrics: worst=%.2fcm seg=%s ground=%.2fcm tri=%.2fcm world=%.2fcm contacts=%d independent=%.2fcm sleep_refusals=%u sweeps=%u\n",
        (double)(pm.worst*100),pm.body>=0?rd_body_defs[pm.body].name:"-",
        (double)(pm.ground*100),(double)(pm.triangle*100),(double)(pm.world*100),
        pm.contacts,(double)(r.pen_sleep*100),S.pen_sleep_refusals,S.pen_sweeps);
      CHECK(pm.body>=0&&pm.contacts>0,"metrics name a segment and count contacts");
      /* solver metric is zero-thickness/sampled, independent is solid/dense:
       * they must be same order, metric must not hide >1cm */
      CHECK(pm.worst>=r.pen_sleep-0.010f,"metrics do not hide >1cm of independent sink"); }
    /* margin hook default 0, settable */
    { rd_init(&S,STAND,0); CHECK(S.contact_margin==0.0f,"contact margin defaults 0 (tracks carry envelope)");
      rd_set_contact_margin(&S,0.02f); CHECK(S.contact_margin==0.02f,"margin hook sets 2cm");
      rd_set_contact_margin(&S,9.0f); CHECK(S.contact_margin<=0.06f,"margin clamped"); }
#endif

    printf("== perf (host, relative) ==\n");
    { /* dense enclosure like tri suite: tessellated wall+floor-ish */
      mesh_clear();
      for(int i=0;i<32;i++) for(int j=0;j<12;j++)
          wall_y(1.6f,-4.0f+i*.25f,-3.75f+i*.25f,j*.25f,(j+1)*.25f);
      for(int i=0;i<16;i++) for(int j=0;j<16;j++)
          quad(rd_v(-4+i*.5f,-4+j*.5f,0),rd_v(-3.5f+i*.5f,-4+j*.5f,0),
               rd_v(-3.5f+i*.5f,-3.5f+j*.5f,0),rd_v(-4+i*.5f,-3.5f+j*.5f,0));
      int ntris=mesh_n;
      double t0=now_s(); int steps=0;
      for(int rep=0;rep<20;rep++){
          rd_init(&S,STAND,0); rd_set_triangles(&S,mesh,mesh_n,0);
          rd_set_death_profile(&S,0,RD_IMPULSE_HEAVY,7); rd_impulse(&S,rd_v(0,1,.05f),6);
          for(int k=0;k<60&&!S.sleeping;k++){ rd_step(&S,1.0f/30); steps++; } }
      double el=now_s()-t0;
      printf("  %d tris, %d awake steps, %.3f ms/step (incl install/20)\n",ntris,steps,el*1000/steps);
      mesh_clear(); t0=now_s(); steps=0;
      for(int rep=0;rep<20;rep++){
          rd_init(&S,STAND,0);
          rd_set_death_profile(&S,0,RD_IMPULSE_HEAVY,7); rd_impulse(&S,rd_v(0,1,.05f),6);
          for(int k=0;k<60&&!S.sleeping;k++){ rd_step(&S,1.0f/30); steps++; } }
      el=now_s()-t0; printf("  0 tris, %d awake steps, %.3f ms/step\n",steps,el*1000/steps); }

    printf("%d checks, %d failures\n",checks,fails);
    return fails?1:0;
}
