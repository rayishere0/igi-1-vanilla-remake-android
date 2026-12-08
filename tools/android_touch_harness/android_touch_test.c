/* Old-port touch roles harness: synthetic fingers, no SDL/game/device. */
#include "android_touch.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define DW 1920
#define DH 1080
static int failures, checks;
#define CHECK(cond,msg) do{checks++;if(!(cond)){failures++;printf("FAIL %s:%d %s\n",__FILE__,__LINE__,msg);}}while(0)

enum { FIRE_R, SCOPE, RELOAD, JUMP, CROUCH, PEEK, ZIN, ZOUT, FIRE_L,
       WEAPON, USE, MENU, MAP, BINO, STICK };
static AtButton btn(int id,float cx,float cy,float r,int aims,int text){
    AtButton b;memset(&b,0,sizeof(b));b.id=id;b.cx=cx;b.cy=cy;b.radius=r;
    b.w=text?110:r*2;b.h=text?72:r*2;b.x=cx-b.w/2;b.y=cy-b.h/2;
    b.visible=1;b.is_stick=id==STICK;b.aims=aims;b.text_only=text;return b;
}
static AtFrame frame(AtMode mode){
    AtFrame f;memset(&f,0,sizeof(f));f.dw=DW;f.dh=DH;f.mode=mode;f.sensitivity=1;
    f.stick_cx=250;f.stick_cy=DH-230;f.stick_reach=120;
    AtButton bs[]={
      btn(FIRE_R,DW-300,DH-230,80,1,0),btn(SCOPE,DW-470,DH-400,62,0,0),
      btn(RELOAD,DW-505,DH-190,62,0,0),btn(JUMP,DW-300,DH-430,62,0,0),
      btn(CROUCH,DW-110,DH-170,50,0,0),btn(PEEK,DW-110,DH-315,50,0,0),
      btn(ZIN,DW-110,DH-600,36,0,0),btn(ZOUT,DW-110,DH-495,36,0,0),
      btn(FIRE_L,250,DH-540,68,0,0),btn(WEAPON,DW/2,DH-90,62,0,0),
      btn(USE,DW/2,DH-250,50,0,0),btn(MENU,DW-80,80,36,0,1),
      btn(MAP,DW-173.6f,80,36,0,1),btn(BINO,DW-267.2f,80,36,0,0),
      btn(STICK,250,DH-230,120,0,0)};
    f.n_buttons=15;memcpy(f.buttons,bs,sizeof(bs));return f;
}
static AtOut poll(AtMode mode){AtFrame f=frame(mode);AtOut o;at_poll(&f,&o);at_poll_end();return o;}
static int has(const AtOut*o,int id,int down){
    for(int i=0;i<o->n_events;i++)
        if(o->ev[i].kind==AT_EV_BUTTON&&o->ev[i].a==id&&o->ev[i].b==down)return 1;
    return 0;
}
static int mouse_x(const AtOut*o){int x=0;for(int i=0;i<o->n_events;i++)if(o->ev[i].kind==AT_EV_MOUSE_MOVE)x+=o->ev[i].a;return x;}
static void down(int id,float x,float y){at_finger_down(id,x/DW,y/DH,DW,DH);}
static void move(int id,float x,float y){at_finger_move(id,x/DW,y/DH,DW,DH);}

int main(void){
    AtOut o;
    /* Every Play button, in old layout order; right Fire aims, left does not. */
    struct{int id;float x,y;} spots[]={
      {FIRE_R,DW-300,DH-230},{SCOPE,DW-470,DH-400},{RELOAD,DW-505,DH-190},
      {JUMP,DW-300,DH-430},{CROUCH,DW-110,DH-170},{PEEK,DW-110,DH-315},
      {ZIN,DW-110,DH-600},{ZOUT,DW-110,DH-495},{FIRE_L,250,DH-540},
      {WEAPON,DW/2,DH-90},{USE,DW/2,DH-250},{MENU,DW-80,80},
      {MAP,DW-173.6f,80},{BINO,DW-267.2f,80}};
    for(unsigned i=0;i<sizeof(spots)/sizeof(spots[0]);i++){
        at_reset();o=poll(AT_MODE_PLAY);
        down(1,spots[i].x,spots[i].y);o=poll(AT_MODE_PLAY);
        CHECK(has(&o,spots[i].id,1),"button down");
        at_finger_up(1);o=poll(AT_MODE_PLAY);
        CHECK(has(&o,spots[i].id,0),"button up in the lift poll (press was sent)");
    }
    /* Hit priority: first layout element wins an overlap. */
    at_reset();o=poll(AT_MODE_PLAY);
    { AtFrame f=frame(AT_MODE_PLAY); f.buttons[1].cx=f.buttons[0].cx; f.buttons[1].cy=f.buttons[0].cy;
      down(1,DW-300,DH-230); at_poll(&f,&o); at_poll_end(); }
    CHECK(has(&o,FIRE_R,1)&&!has(&o,SCOPE,1),"layout-order hit priority");
    at_finger_up(1);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    /* Right Fire drag aims; left Fire drag does not. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,DW-300,DH-230);o=poll(AT_MODE_PLAY);
    move(1,DW-100,DH-230);o=poll(AT_MODE_PLAY);
    CHECK(mouse_x(&o)>0,"right Fire drag aims");
    at_finger_up(1);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    at_reset();o=poll(AT_MODE_PLAY);down(1,250,DH-540);o=poll(AT_MODE_PLAY);
    move(1,450,DH-540);o=poll(AT_MODE_PLAY);
    CHECK(mouse_x(&o)==0,"left Fire never aims");
    at_finger_up(1);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    /* Floating stick: left zone, origin at thumb, hysteresis, diagonal. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,500,700);o=poll(AT_MODE_PLAY);
    CHECK(o.stick_active&&fabsf(o.stick_ox-500)<2&&fabsf(o.stick_oy-700)<2,"floating origin");
    move(1,500,700-50);o=poll(AT_MODE_PLAY);
    CHECK(o.stick_want[0]==1,"stick up engages past 0.35");
    move(1,500,700-30);o=poll(AT_MODE_PLAY);
    CHECK(o.stick_want[0]==1,"stick hysteresis holds above 0.22");
    move(1,500,700-20);o=poll(AT_MODE_PLAY);
    CHECK(o.stick_want[0]==0,"stick releases at/below 0.22");
    move(1,500+90,700-90);o=poll(AT_MODE_PLAY);
    CHECK(o.stick_want[0]&&o.stick_want[3],"stick diagonal");
    CHECK(fabsf(sqrtf(o.stick_x*o.stick_x+o.stick_y*o.stick_y)-1.0f)<0.01f,"stick clamped");
    at_finger_up(1);o=poll(AT_MODE_PLAY);
    CHECK(!o.stick_active,"stick inactive after lift");
    /* Second left finger becomes Look while stick is claimed. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,400,800);o=poll(AT_MODE_PLAY);
    down(2,500,800);o=poll(AT_MODE_PLAY);move(2,700,800);o=poll(AT_MODE_PLAY);
    CHECK(mouse_x(&o)>0,"second left finger looks");
    at_finger_up(1);at_finger_up(2);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    /* Look smoothing 3/4+1/4: raw 200px, then 0 -> 150px, then 50px
     * (x1276/1920 counts/px = ~99, then ~33; remainder carried). */
    at_reset();o=poll(AT_MODE_PLAY);down(1,1000,500);o=poll(AT_MODE_PLAY);
    move(1,1200,500);o=poll(AT_MODE_PLAY);
    int first=mouse_x(&o);
    o=poll(AT_MODE_PLAY);int second=mouse_x(&o);
    CHECK(first>95&&first<105,"look smoothing puts 3/4 in first poll");
    CHECK(second>30&&second<38,"look smoothing 1/4 tail next poll");
    o=poll(AT_MODE_PLAY); CHECK(mouse_x(&o)==0,"look smoothing ends");
    at_finger_up(1);o=poll(AT_MODE_PLAY);
    /* Mode change ignores fingers already down and releases buttons. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,DW-300,DH-230);o=poll(AT_MODE_PLAY);
    CHECK(has(&o,FIRE_R,1),"setup fire");
    o=poll(AT_MODE_POINTER);
    CHECK(has(&o,FIRE_R,0),"mode change releases fire");
    o=poll(AT_MODE_PLAY);
    CHECK(!has(&o,FIRE_R,1),"held finger ignored after mode change");
    at_finger_up(1);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    down(1,DW-300,DH-230);o=poll(AT_MODE_PLAY);
    CHECK(has(&o,FIRE_R,1),"fresh finger works after lift");
    at_finger_up(1);o=poll(AT_MODE_PLAY);o=poll(AT_MODE_PLAY);
    /* Down+up between polls is never lost. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,DW/2,DH-90);at_finger_up(1);
    o=poll(AT_MODE_PLAY);CHECK(has(&o,WEAPON,1),"fast tap down seen");
    o=poll(AT_MODE_PLAY);CHECK(has(&o,WEAPON,0),"fast tap up follows");
    /* Non-Play modes emit no buttons/look. */
    at_reset();o=poll(AT_MODE_COMPUTER);down(1,DW-90,90);o=poll(AT_MODE_COMPUTER);
    CHECK(o.n_events==0,"computer raw bridge owns pointer");
    at_finger_up(1);o=poll(AT_MODE_COMPUTER);
    at_reset();o=poll(AT_MODE_CUTSCENE);down(1,960,540);o=poll(AT_MODE_CUTSCENE);
    CHECK(o.n_events==0,"cutscene buttons inert");
    /* Motion dragged before the lift counts in the lift poll. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,1000,500);o=poll(AT_MODE_PLAY);
    move(1,1200,500);at_finger_up(1);o=poll(AT_MODE_PLAY);
    CHECK(mouse_x(&o)>95,"ended look finger's final delta not dropped");
    /* Two fingers on one button: release only when the last lifts,
     * and in that same poll. */
    at_reset();o=poll(AT_MODE_PLAY);
    down(1,DW-300,DH-230);down(2,DW-320,DH-230);o=poll(AT_MODE_PLAY);
    CHECK(has(&o,FIRE_R,1),"shared button down");
    at_finger_up(1);o=poll(AT_MODE_PLAY);
    CHECK(!has(&o,FIRE_R,0),"shared button held by second finger");
    at_finger_up(2);o=poll(AT_MODE_PLAY);
    CHECK(has(&o,FIRE_R,0),"shared button up in last lift poll");
    /* Slow drag: 1px/poll for 30 polls keeps its true total
     * (~30*1276/1920 = 20 counts) via the carried remainder, instead
     * of rounding to 0 or 1 count every poll. */
    at_reset();o=poll(AT_MODE_PLAY);down(1,1000,500);o=poll(AT_MODE_PLAY);
    { int total=0; for(int i=1;i<=30;i++){move(1,1000+i,500);o=poll(AT_MODE_PLAY);total+=mouse_x(&o);}
      o=poll(AT_MODE_PLAY);total+=mouse_x(&o);
      CHECK(total>=18&&total<=21,"slow drag total preserved by remainder carry"); }
    at_finger_up(1);o=poll(AT_MODE_PLAY);
    /* Tap-hold bound at a 30 Hz guest sample: a 70 ms hold contains
     * >=2 sample instants at every phase; 34 ms guarantees >=1;
     * 33 ms can fall entirely between samples. (OTC_TAP_HOLD_MS=70
     * keeps the old 100 ms >=2-tick guarantee.) */
    { const double period=1000.0/30.0;
      struct{double hold;int min;} cases[]={{70,2},{34,1},{33,0}};
      for(unsigned ci=0;ci<sizeof(cases)/sizeof(cases[0]);ci++){
        int worst=99;
        for(int ph=0;ph<1000;ph++){
          double first=ph/1000.0*period; int n=0;
          for(double t=first;t<cases[ci].hold;t+=period)n++;
          if(n<worst)worst=n;
        }
        CHECK(worst==cases[ci].min,"tap hold sample-count bound");
      } }
    printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
