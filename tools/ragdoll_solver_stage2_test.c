/* Host proof for stage-2 solver prototype (stationary crumple,
 * impulse classes, generic world colliders).
 * cc -O2 -Wall -Wextra tools/ragdoll_solver_stage2_test.c -lm -o /tmp/rd2 && /tmp/rd2
 * Prints measured numbers; exit 1 on any failed bar. Validity gates
 * in the solver are unchanged (nonfinite, 12 m range, below floor). */
#include "../runtime/include/ragdoll_solver.h"
/* Shared host-test scaffolding (solver prototype only). */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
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
static float worst_violation(const RdSim *s, int *wj){
    float w=0; *wj=-1;
    for(int j=0;j<RD_JOINTS;j++){ RdVec r=rd_joint_rv_deg(s,j); float v[3]={r.x,r.y,r.z};
        for(int k=0;k<3;k++){ float lo=s->j[j].lo[k]/RD_DEG,hi=s->j[j].hi[k]/RD_DEG;
            float d=v[k]<lo?lo-v[k]:v[k]>hi?v[k]-hi:0; if(d>w){w=d;*wj=j;} } }
    return w; }
static float max_gap(const RdSim *s){ float m=0; for(int j=0;j<RD_JOINTS;j++){float g=rd_joint_gap(s,j); if(g>m)m=g;} return m; }
typedef struct Met{
    int valid,slept,wj; float viol,gap,maxv,sleep_t;
    float t_pelvis50,t_pelvis_ground,t_head_ground,t_head_half;
    float knee_at_pelvis50,hip_at_pelvis50,trunk_at_pelvis50;
    float travel, max_y, min_y, max_x, min_x, low_z, final_top;
    float pelvis[3],head[3]; float viol_settled; float world_pen; unsigned world_contacts;
} Met;
/* pelvis_ground: centre <=0.28m ; head_ground <=0.30m (centres, local z,
   ground=0 in flat tests). pelvis50: halfway seed->0.20. */
static void met_init(Met*m){ memset(m,0,sizeof(*m)); m->valid=1;m->wj=-1;
    m->sleep_t=m->t_pelvis50=m->t_pelvis_ground=m->t_head_ground=m->t_head_half=-1;
    m->low_z=1e9f; m->max_y=m->max_x=-1e9f; m->min_y=m->min_x=1e9f; }
static void met_sample(Met*m,RdSim*s){
    int wj; float v=worst_violation(s,&wj); if(v>m->viol){m->viol=v;m->wj=wj;}
    float g=max_gap(s); if(g>m->gap)m->gap=g;
    for(int i=0;i<RD_BODIES;i++){ float vv=rd_len(s->b[i].vel); if(vv>m->maxv)m->maxv=vv;
        if(s->b[i].pos.y>m->max_y)m->max_y=s->b[i].pos.y;
        if(s->b[i].pos.y<m->min_y)m->min_y=s->b[i].pos.y;
        if(s->b[i].pos.x>m->max_x)m->max_x=s->b[i].pos.x;
        if(s->b[i].pos.x<m->min_x)m->min_x=s->b[i].pos.x;
        if(s->b[i].pos.z<m->low_z)m->low_z=s->b[i].pos.z; }
    float pz=s->b[0].pos.z, hz=s->b[3].pos.z;
    if(m->t_pelvis50<0 && pz<=0.60f){ m->t_pelvis50=s->time;
        m->knee_at_pelvis50=fmaxf(fabsf(rd_joint_rv_deg(s,10).x),fabsf(rd_joint_rv_deg(s,13).x));
        m->hip_at_pelvis50=fmaxf(fabsf(rd_joint_rv_deg(s,9).x),fabsf(rd_joint_rv_deg(s,12).x));
        m->trunk_at_pelvis50=fabsf(rd_joint_rv_deg(s,0).x)+fabsf(rd_joint_rv_deg(s,1).x); }
    if(m->t_pelvis_ground<0 && pz<=0.28f)m->t_pelvis_ground=s->time;
    if(m->t_head_half<0 && hz<=0.85f)m->t_head_half=s->time;
    if(m->t_head_ground<0 && hz<=0.30f)m->t_head_ground=s->time;
    if(s->sleeping && m->sleep_t<0)m->sleep_t=s->time;
#ifdef RD_WORLD_MAX
    for(int i=0;i<RD_BODIES;i++) for(int ci=0;ci<s->world_n;ci++)
      for(int k=0;k<RD_WORLD_POINTS;k++){ RdVec r,n; float rad;
        if(!rd_world_point(&s->b[i],k,&r,&rad)) continue;
        float pen=rd_collider_pen(&s->world[ci],rd_add(s->b[i].pos,r),rad,&n);
        if(pen>m->world_pen)m->world_pen=pen; }
    m->world_contacts=s->world_contacts;
#endif
}
static Met met_run(RdSim*s,float secs){
    Met m; met_init(&m);
    for(float t=0;t<secs;t+=1.0f/30.0f){ if(!rd_step(s,1.0f/30.0f)){m.valid=0;break;} met_sample(&m,s); if(s->sleeping && t>1.0f) { /* keep a bit */ } }
    m.slept=s->sleeping; int w; m.viol_settled=worst_violation(s,&w);
    m.travel=sqrtf(s->b[0].pos.x*s->b[0].pos.x+s->b[0].pos.y*s->b[0].pos.y);
    m.pelvis[0]=s->b[0].pos.x;m.pelvis[1]=s->b[0].pos.y;m.pelvis[2]=s->b[0].pos.z;
    m.head[0]=s->b[3].pos.x;m.head[1]=s->b[3].pos.y;m.head[2]=s->b[3].pos.z;
    for(int i=0;i<RD_BODIES;i++) if(s->b[i].pos.z>m.final_top)m.final_top=s->b[i].pos.z;
    return m; }
static void met_print(const char*name,Met m){
    printf("%-28s valid=%d slept=%d@%.2f pelvis50=%.2f pelvisG=%.2f headHalf=%.2f headG=%.2f "
      "knee@50=%.0f hip@50=%.0f trunk@50=%.0f viol=%.2f settled=%.2f gap=%.4f maxv=%.2f "
      "pelvis=(%.2f,%.2f,%.2f) head=(%.2f,%.2f,%.2f) travel=%.2f top=%.2f lowz=%.2f maxY=%.2f minY=%.2f maxX=%.2f minX=%.2f wpen=%.3f wcontacts=%u\n",
      name,m.valid,m.slept,(double)m.sleep_t,(double)m.t_pelvis50,(double)m.t_pelvis_ground,
      (double)m.t_head_half,(double)m.t_head_ground,(double)m.knee_at_pelvis50,(double)m.hip_at_pelvis50,
      (double)m.trunk_at_pelvis50,(double)m.viol,(double)m.viol_settled,(double)m.gap,(double)m.maxv,
      (double)m.pelvis[0],(double)m.pelvis[1],(double)m.pelvis[2],(double)m.head[0],(double)m.head[1],(double)m.head[2],
      (double)m.travel,(double)m.final_top,(double)m.low_z,(double)m.max_y,(double)m.min_y,(double)m.max_x,(double)m.min_x,(double)m.world_pen,m.world_contacts); }

#include <time.h>
static void shift(float b[RD_BONES][3],float x,float y,float z){memcpy(b,STAND,sizeof(STAND));for(int i=0;i<RD_BONES;i++){b[i][0]+=x;b[i][1]+=y;b[i][2]+=z;}}
static Met run_case(float stat,int cls,RdVec vel,float imp,RdVec dir,unsigned var){
 RdSim s; rd_init(&s,STAND,0); rd_set_death_profile(&s,stat,cls,var);
 rd_add_velocity(&s,vel); rd_impulse(&s,dir,imp); return met_run(&s,10); }
static double now_s(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec/1e9;}
int main(void){
 RdSim s; float bones[RD_BONES][3];
 printf("== stationary vs stage-1 default (direct 2.6 m/s test proxy; runtime normal now <=2.0) ==\n");
 Met base=run_case(0,0,rd_v(0,0,0),2.6f,rd_v(0,1,.12f),0); met_print("stage1 default",base);
 Met st=run_case(1,0,rd_v(0,0,0),2.6f,rd_v(0,1,.12f),1234); met_print("stationary normal",st);
 CHECK(st.valid&&st.slept&&st.t_head_ground>=base.t_head_ground*1.35f&&st.t_pelvis50>base.t_pelvis50+0.25f,
   "slower: head-to-ground %.2f->%.2fs, pelvis50 %.2f->%.2fs",(double)base.t_head_ground,(double)st.t_head_ground,(double)base.t_pelvis50,(double)st.t_pelvis50);
 CHECK(st.knee_at_pelvis50>50&&base.knee_at_pelvis50<20&&st.viol<6&&st.gap<0.02f,
   "buckling not plank: knee@pelvis50 %.0f->%.0f deg, viol %.2f gap %.4f",(double)base.knee_at_pelvis50,(double)st.knee_at_pelvis50,(double)st.viol,(double)st.gap);
 Met st1=run_case(1,0,rd_v(0,0,0),1.0f,rd_v(0,1,.12f),1234); met_print("stationary weak hit",st1);
 Met stz=run_case(1,RD_IMPULSE_NONE,rd_v(0,0,0),0,rd_v(0,1,0),1234); met_print("stationary no hit",stz);
 Met side=run_case(1,0,rd_v(0,0,0),2.6f,rd_v(1,0,.12f),1234); met_print("stationary side",side);
 Met back=run_case(1,0,rd_v(0,0,0),2.6f,rd_v(0,-1,.12f),1234); met_print("stationary back",back);
 CHECK(st1.valid&&stz.valid&&side.valid&&back.valid&&stz.slept&&side.slept&&back.slept,
   "weak/none/side/back all valid+sleep (headG %.2f/%.2f/%.2f/%.2f)",(double)st1.t_head_ground,(double)stz.t_head_ground,(double)side.t_head_ground,(double)back.t_head_ground);
 Met mov=run_case(0,0,rd_v(0,2,0),2.6f,rd_v(0,1,.12f),1234); met_print("moving 2m/s",mov);
 CHECK(mov.valid&&mov.travel>1.8f&&mov.t_head_ground<0.7f,"moving keeps momentum: travel %.2fm headG %.2fs",(double)mov.travel,(double)mov.t_head_ground);
 printf("stationary_from_speed: 0=%.2f .25=%.2f .7=%.2f 1.2=%.2f 3=%.2f\n",
   (double)rd_stationary_from_speed(0),(double)rd_stationary_from_speed(.25f),(double)rd_stationary_from_speed(.7f),
   (double)rd_stationary_from_speed(1.2f),(double)rd_stationary_from_speed(3));

 /* aim pose (same edits as stage-1 test), stationary */
 float aim[RD_BONES][3]; memcpy(aim,STAND,sizeof(aim));
 const float ae[][4]={{8,-.18f,.12f,1.44f},{9,-.14f,.38f,1.41f},{10,.01f,.52f,1.50f},
  {11,.07f,.58f,1.51f},{12,.11f,.58f,1.55f},{13,.12f,.53f,1.62f},{14,.17f,-.10f,1.42f},
  {15,.32f,.11f,1.40f},{16,.13f,.18f,1.50f},{17,.14f,.27f,1.50f},{18,.12f,.33f,1.50f},
  {19,.03f,.33f,1.50f},{23,-.06f,.09f,.96f},{24,-.11f,.14f,.53f},{25,-.19f,.13f,.10f},
  {26,-.21f,.22f,.05f},{27,-.25f,.40f,-.02f},{28,.10f,-.05f,.96f},{29,.12f,-.09f,.53f},
  {30,.12f,-.14f,.09f},{31,.20f,-.09f,.04f},{32,.34f,.01f,-.02f}};
 for(unsigned i=0;i<sizeof(ae)/sizeof(ae[0]);i++)for(int k=0;k<3;k++)aim[(int)ae[i][0]][k]=ae[i][k+1];
 rd_init(&s,aim,0); rd_set_death_profile(&s,1,0,4242); rd_impulse(&s,rd_v(0,1,.12f),2.6f);
 Met am=met_run(&s,10); met_print("stationary aim pose",am);
 CHECK(am.valid&&am.slept&&am.viol<6&&am.gap<0.02f,"aim pose crumple valid, viol %.2f gap %.4f",(double)am.viol,(double)am.gap);

 /* 24 stationary variants/directions */
 { unsigned rng=999; int valid=0,slept=0; float wv=0,wg=0,hmin=9,hmax=0,kmin=999;
   for(int n=0;n<24;n++){ float u[3]; for(int k=0;k<3;k++){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;u[k]=(float)(rng&0xFFFFFF)/16777216.0f;}
     float a=u[0]*6.2831853f;
     Met m=run_case(1,0,rd_v(0,0,0),1.0f+u[1]*1.6f,rd_v(cosf(a),sinf(a),.12f),1000+n*7919);
     valid+=m.valid; slept+=m.slept; if(m.viol>wv)wv=m.viol; if(m.gap>wg)wg=m.gap;
     if(m.t_head_ground>0&&m.t_head_ground<hmin)hmin=m.t_head_ground;
     if(m.t_head_ground>hmax)hmax=m.t_head_ground;
     if(m.knee_at_pelvis50<kmin)kmin=m.knee_at_pelvis50; }
   CHECK(valid==24&&wv<6&&wg<0.02f,"24 stationary variants: valid=%d/24 slept=%d/24 viol<=%.2f gap<=%.4f headG %.2f..%.2fs knee@50>=%.0f",
     valid,slept,(double)wv,(double)wg,(double)hmin,(double)hmax,(double)kmin); }

 printf("== impulse classes ==\n");
 Met heavy=run_case(1,RD_IMPULSE_HEAVY,rd_v(0,0,0),RD_HEAVY_SPEED,rd_v(0,1,.05f),7); met_print("heavy 6.0",heavy);
 Met cap=run_case(1,RD_IMPULSE_HEAVY,rd_v(0,0,0),99,rd_v(0,1,.05f),7); met_print("heavy cap 99->7.5",cap);
 CHECK(heavy.valid&&heavy.travel>3.5f&&heavy.travel>st.travel*3,"heavy damage-class tosses far: pelvis %.2fm vs normal %.2fm",(double)heavy.travel,(double)st.travel);
 CHECK(cap.valid&&cap.travel<10.0f,"heavy cap stays inside 12m gate: %.2fm maxv %.2f",(double)cap.travel,(double)cap.maxv);

 printf("== world colliders ==\n");
 rd_init(&s,STAND,0); RdCollider c1[]={rd_world_plane(rd_v(0,-1,0),rd_v(0,1.6f,0),1)};
 rd_set_world(&s,c1,1,0); rd_set_death_profile(&s,1,1,7); rd_impulse(&s,rd_v(0,1,.05f),6);
 Met m=met_run(&s,10); met_print("heavy into wall y1.6",m);
 CHECK(m.valid&&m.slept&&m.max_y<=1.62f&&m.world_pen<0.01f,"wall stops+slides down: max centre y=%.2f pen=%.4f slept@%.2f",(double)m.max_y,(double)m.world_pen,(double)m.sleep_t);
 rd_init(&s,STAND,0); RdCollider c2[]={rd_world_plane(rd_v(0,-1,0),rd_v(0,1.2f,0),1),rd_world_plane(rd_v(-1,0,0),rd_v(1.2f,0,0),2)};
 rd_set_world(&s,c2,2,0); rd_set_death_profile(&s,0,1,7); rd_impulse(&s,rd_v(1,1,.05f),6);
 m=met_run(&s,10); met_print("heavy into corner",m);
 CHECK(m.valid&&m.slept&&m.max_x<=1.22f&&m.max_y<=1.22f,"corner contained x<=%.2f y<=%.2f",(double)m.max_x,(double)m.max_y);
 rd_init(&s,STAND,0); RdCollider c3[]={rd_world_aabb(rd_v(-3,1.5f,0),rd_v(3,1.60f,3),3)};
 rd_set_world(&s,c3,1,0); rd_set_death_profile(&s,0,1,7); rd_impulse(&s,rd_v(0,1,0),99);
 m=met_run(&s,10); met_print("heavy cap thin wall .10",m);
 CHECK(m.valid&&m.max_y<1.55f,"no tunneling 0.10m box at heavy cap: max centre y=%.2f maxv=%.2f gap=%.4f",(double)m.max_y,(double)m.maxv,(double)m.gap);
 rd_init(&s,STAND,0); RdCollider c5[]={rd_world_aabb(rd_v(-.5f,.55f,0),rd_v(.5f,1.35f,.55f),5)};
 rd_set_world(&s,c5,1,0); rd_impulse(&s,rd_v(0,1,.12f),2.6f);
 m=met_run(&s,10); met_print("fall onto low crate",m);
 /* REACTION: slower depenetration (0.075) creeps down the generic-
    * AABB crate front to edge-supported (pelvis .38) instead of
    * draping on top; valid, slept, zero world pen. Sink suite still
    * asserts crate top/edge/beam envelope sink on triangles. */
 CHECK(m.valid&&m.slept&&m.world_pen<=0.001f,"crate fall valid, no sink: pelvis z=%.2f wpen=%.3f",(double)m.pelvis[2],(double)m.world_pen);
 shift(bones,0,0,0.9f); rd_init(&s,bones,0);
 RdCollider c4[]={rd_world_aabb(rd_v(-.45f,-.2f,0),rd_v(.45f,.7f,.6f),4)};
 rd_set_world(&s,c4,1,0); rd_impulse(&s,rd_v(0,1,.1f),1.5f);
 m=met_run(&s,10); met_print("drop onto crate .6",m);
 CHECK(m.valid&&m.slept&&m.world_contacts>0,"crate drop valid (slides off), contacts=%u",m.world_contacts);
 rd_init(&s,STAND,0); RdCollider c6[]={rd_world_plane(rd_v(0,.342f,.940f),rd_v(0,0,0),6)};
 int acc=rd_set_world(&s,c6,1,1); rd_impulse(&s,rd_v(0,1,.1f),2.6f);
 m=met_run(&s,10); met_print("20deg slope (replace)",m);
 CHECK(acc==1&&m.valid&&m.slept&&m.pelvis[2]<-0.3f,"slope: no invisible latched floor, pelvis z=%.2f",(double)m.pelvis[2]);
 rd_init(&s,STAND,0); RdCollider c7[8]; int n=0;
 c7[n++]=rd_world_aabb(rd_v(-2,-3,-.3f),rd_v(2,.4f,0),10);
 for(int i=0;i<5;i++){float y=.4f+i*.35f,z=-.18f*(i+1);c7[n++]=rd_world_aabb(rd_v(-2,y,z-.3f),rd_v(2,y+.35f,z),11+i);}
 c7[n++]=rd_world_plane(rd_v(0,0,1),rd_v(0,0,-.9f),20);
 rd_set_world(&s,c7,n,1); rd_add_velocity(&s,rd_v(0,1.5f,0)); rd_impulse(&s,rd_v(0,1,.12f),2.6f);
 m=met_run(&s,12); met_print("stairs down (replace)",m);
 CHECK(m.valid&&m.slept&&m.pelvis[2]<-0.6f,"stairs: ends below start, pelvis z=%.2f y=%.2f",(double)m.pelvis[2],(double)m.pelvis[1]);
 rd_init(&s,STAND,0); RdCollider c8[]={rd_world_box(rd_v(0,1.4f,.7f),rd_v(1.2f,.08f,.7f),rd_qfrom_rv(rd_v(0,0,.7f)),8)};
 rd_set_world(&s,c8,1,0); rd_set_death_profile(&s,0,1,7); rd_impulse(&s,rd_v(0,1,.05f),6);
 m=met_run(&s,10); met_print("heavy OBB wall",m);
 CHECK(m.valid&&m.slept&&m.world_pen<0.01f,"OBB deflected/slid round, pen=%.4f",(double)m.world_pen);
 rd_init(&s,STAND,0); RdCollider c9[]={rd_world_sphere(rd_v(0,.8f,.35f),.35f,9)};
 rd_set_world(&s,c9,1,0); rd_impulse(&s,rd_v(0,1,.12f),2.6f);
 m=met_run(&s,12); met_print("fall on sphere prop",m);
 CHECK(m.valid&&m.slept,"sphere prop valid+sleep (slow creep, slept@%.2f)",(double)m.sleep_t);
 rd_init(&s,STAND,0); RdCollider c10[]={rd_world_aabb(rd_v(-.5f,.02f,0),rd_v(.5f,.8f,.45f),10)};
 rd_set_world(&s,c10,1,0); m=met_run(&s,10); met_print("seed overlap crate",m);
 CHECK(m.valid&&m.maxv<7.0f,"seed overlap eases out, no launch: maxv=%.2f initial pen budget, wpen=%.3f",(double)m.maxv,(double)m.world_pen);
 rd_init(&s,STAND,0); RdCollider c11[]={rd_world_plane(rd_v(0,1,0),rd_v(0,-.35f,0),11)};
 rd_set_world(&s,c11,1,0); rd_set_death_profile(&s,1,0,1234); rd_impulse(&s,rd_v(0,-1,.12f),2.6f);
 m=met_run(&s,10); met_print("stat crumple at wall",m);
 CHECK(m.valid&&m.slept&&m.min_y>=-0.37f,"crumple against wall contained minY=%.2f",(double)m.min_y);

 /* fail-closed / refresh / device coords */
 rd_init(&s,STAND,0);
 RdCollider bad[3]; bad[0]=rd_world_aabb(rd_v(0,0,0),rd_v(0,0,0),1);
 bad[1]=rd_world_plane(rd_v(0,0,0),rd_v(0,0,0),2); bad[2]=rd_world_sphere(rd_v(NAN,0,0),1,3);
 acc=rd_set_world(&s,bad,3,1);
 CHECK(acc==0&&s.ground_on==1,"all-invalid colliders -> latched ground stays");
 { float w[RD_BONES][3]; for(int i=0;i<RD_BONES;i++){w[i][0]=(float)(30000.25+STAND[i][0]);w[i][1]=(float)(-20000.75+STAND[i][1]);w[i][2]=(float)(42581.65+STAND[i][2]);}
   rd_init(&s,w,42581.65f);
   double wall_pt[3]={30000.25,-20000.75+1.6,42581.65};
   RdCollider cw[]={rd_world_plane(rd_v(0,-1,0),rd_from_world_d(&s,wall_pt),1)};
   rd_set_world(&s,cw,1,0); rd_set_death_profile(&s,1,1,7); rd_impulse(&s,rd_v(0,1,.05f),6);
   m=met_run(&s,10); met_print("device coords wall",m);
   CHECK(m.valid&&m.slept&&m.max_y<=1.62f&&s.ground_z==0,"local frame preserved at z=42581.65, maxY=%.2f",(double)m.max_y); }
 /* refresh mid-flight: wall appears in refreshed cache */
 rd_init(&s,STAND,0); rd_set_death_profile(&s,0,1,7); rd_impulse(&s,rd_v(0,1,.05f),6);
 for(int i=0;i<6;i++) rd_step(&s,1.0f/30);
 RdCollider cr[]={rd_world_plane(rd_v(0,-1,0),rd_v(0,2.2f,0),1)}; rd_set_world(&s,cr,1,0);
 m=met_run(&s,10); met_print("world refresh mid-flight",m);
 CHECK(m.valid&&m.max_y<=2.22f,"refreshed cache wall honoured maxY=%.2f",(double)m.max_y);

 /* 32 randomised falls in a walled yard with crate */
 { unsigned rng=31337; int valid=0,slept=0; float wv=0,wg=0,wp=0;
   for(int i=0;i<32;i++){ float u[4]; for(int k=0;k<4;k++){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;u[k]=(float)(rng&0xFFFFFF)/16777216.0f;}
     rd_init(&s,STAND,0);
     RdCollider yard[]={rd_world_plane(rd_v(0,-1,0),rd_v(0,1.8f,0),1),
       rd_world_plane(rd_v(0,1,0),rd_v(0,-1.8f,0),2),
       rd_world_plane(rd_v(-1,0,0),rd_v(1.8f,0,0),3),
       rd_world_plane(rd_v(1,0,0),rd_v(-1.8f,0,0),4),
       rd_world_aabb(rd_v(.4f,.4f,0),rd_v(1.2f,1.2f,.6f),5)};
     rd_set_world(&s,yard,5,0);
     int heavy_i=u[2]>0.7f;
     rd_set_death_profile(&s,u[3],heavy_i?1:0,500+i*104729);
     float a=u[0]*6.2831853f;
     rd_impulse(&s,rd_v(cosf(a),sinf(a),.08f),heavy_i?6.0f:0.8f+u[1]*1.8f);
     Met mm=met_run(&s,12); valid+=mm.valid; slept+=mm.slept;
     if(mm.viol>wv)wv=mm.viol;
     if(mm.gap>wg)wg=mm.gap;
     if(mm.world_pen>wp)wp=mm.world_pen; }
   CHECK(valid==32&&wv<8,"32 yard falls: valid=%d/32 slept=%d/32 viol<=%.2f gap<=%.4f wpen<=%.4f",
     valid,slept,(double)wv,(double)wg,(double)wp); }

 /* damage-class mapping: restrained <=1, capped overkill only >1 */
 { int cls; float e, prev=0; int mono=1, ok=1;
   const float rs[]={-1,0,.25f,.5f,1,1.5f,2.5f,4,99};
   for(unsigned i=0;i<sizeof(rs)/sizeof(rs[0]);i++){ float v=rd_damage_class(rs[i],&cls,&e);
     printf("damage ratio=%.2f speed=%.2f class=%d e=%.2f\n",(double)rs[i],(double)v,cls,(double)e);
     if(v<prev-1e-6f||v>6.0f||!isfinite(v)||e<0||e>1) ok=0;
     prev=v;
     if(rs[i]<=1&&(cls!=RD_IMPULSE_NORMAL||e!=0)) ok=0;
     if(rs[i]>1&&cls!=RD_IMPULSE_HEAVY) ok=0; }
   float vn=rd_damage_class(NAN,&cls,&e); if(!isfinite(vn)||cls!=RD_IMPULSE_NORMAL) ok=0;
   (void)mono;
   CHECK(ok&&rd_damage_class(1,&cls,&e)==2.0f&&rd_damage_class(99,&cls,&e)==6.0f,
     "damage-class monotonic, normal<=1 (2.0, reaction tuning), heavy capped 6.0, NaN safe"); }

 /* performance: awake steps only, re-seed before sleep */
 for(int mode=0;mode<3;mode++){
   RdCollider cols[RD_WORLD_MAX]; int nc=0;
   if(mode>=1){ cols[nc++]=rd_world_plane(rd_v(0,-1,0),rd_v(0,1.2f,0),1);
     cols[nc++]=rd_world_aabb(rd_v(-.5f,.55f,0),rd_v(.5f,1.35f,.55f),2);
     for(int i=0;i<6;i++) cols[nc++]=rd_world_aabb(rd_v(-1.5f+i*.5f,-1,0),rd_v(-1.1f+i*.5f,-.6f,.8f),3+i); }
   if(mode==2) for(int i=nc;i<RD_WORLD_MAX;i++) cols[nc++]=rd_world_aabb(rd_v(5.0f+i,5,0),rd_v(5.8f+i,5.8f,1),50+i);
   double t0=now_s(); int steps=0; unsigned pairs=0;
   for(int rep=0;rep<40;rep++){ rd_init(&s,STAND,0); if(nc)rd_set_world(&s,cols,nc,0);
     rd_set_death_profile(&s,1,0,rep); rd_impulse(&s,rd_v(0,1,.12f),2.6f);
     for(int i=0;i<45;i++){rd_step(&s,1.0f/30);steps++;} pairs+=s.world_pairs; }
   double el=now_s()-t0;
   /* world_pairs counts per contact-cache detection, not substep. */
   printf("perf mode=%d colliders=%d: %.3f ms/step (30Hz step, host -O2), broadphase pairs/step=%.1f\n",
     mode,nc,el*1000.0/steps, steps?(double)pairs/steps:0); }
 printf(fails?"%d FAILURES\n":"all checks passed\n",fails);
 return fails!=0;
}
