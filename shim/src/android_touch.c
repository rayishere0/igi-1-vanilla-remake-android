/* Old completed IGI 1 port touch state/roles. See android_touch.h.
 * Look: 1276 retail counts per full-width drag equals the old port's
 * turn at retail sensitivity 0.4. Stick hysteresis is the old value.
 * Look smoothing is 3/4 current + 1/4 previous poll (was 1/2 + 1/2):
 * same steady-state gain, half the centroid lag, and the sub-count
 * remainder is carried so slow drags are not rounded away. */
#include "android_touch.h"
#include <math.h>
#include <string.h>
#define LOOK_COUNTS_PER_FULL_WIDTH 1276.0f
#define STICK_ENGAGE 0.35f
#define STICK_RELEASE 0.22f
typedef enum Role { ROLE_NONE, ROLE_STICK, ROLE_LOOK, ROLE_BUTTON, ROLE_IGNORED } Role;
typedef struct Finger { int active; AtFingerRec rec; Role role; int button; int aims; int assigned; int down_sent; } Finger;
static Finger fingers[AT_MAX_FINGERS];
static AtMode last_mode = AT_MODE_NONE;
static int have_mode;
static int wanted[AT_MAX_BUTTONS];
static int n_wanted;
static float last_look_x, last_look_y;
static float look_frac_x, look_frac_y;   /* sub-count remainder, carried */
static uint8_t dir_held[4];
static int stick_finger = -1;
static float stick_ox, stick_oy;
static Finger *find_finger(int64_t id){for(int i=0;i<AT_MAX_FINGERS;i++)if(fingers[i].active&&fingers[i].rec.id==id)return &fingers[i];return NULL;}
static Finger *free_finger(void){for(int i=0;i<AT_MAX_FINGERS;i++)if(!fingers[i].active)return &fingers[i];return NULL;}
void at_finger_down(int64_t id,float nx,float ny,int dw,int dh){Finger*f=find_finger(id);if(!f)f=free_finger();if(!f)return;memset(f,0,sizeof(*f));f->active=1;f->rec.id=id;f->rec.x=f->rec.start_x=(int)(nx*(float)dw);f->rec.y=f->rec.start_y=(int)(ny*(float)dh);f->rec.began=1;f->button=-1;}
void at_finger_move(int64_t id,float nx,float ny,int dw,int dh){Finger*f=find_finger(id);if(!f||f->rec.ended)return;int x=(int)(nx*(float)dw),y=(int)(ny*(float)dh);f->rec.dx+=x-f->rec.x;f->rec.dy+=y-f->rec.y;f->rec.x=x;f->rec.y=y;}
void at_finger_up(int64_t id){Finger*f=find_finger(id);if(f)f->rec.ended=1;}
void at_touch_report(TouchReport*t){memset(t,0,sizeof(*t));for(int i=0;i<AT_MAX_FINGERS&&t->n<AT_MAX_FINGERS;i++)if(fingers[i].active)t->r[t->n++]=fingers[i].rec;}
void at_reset(void){memset(fingers,0,sizeof(fingers));memset(wanted,0,sizeof(wanted));n_wanted=0;last_look_x=last_look_y=0;look_frac_x=look_frac_y=0;memset(dir_held,0,sizeof(dir_held));stick_finger=-1;have_mode=0;last_mode=AT_MODE_NONE;}
void at_poll_end(void){for(int i=0;i<AT_MAX_FINGERS;i++){if(!fingers[i].active)continue;if(fingers[i].rec.ended){if(stick_finger==i)stick_finger=-1;memset(&fingers[i],0,sizeof(fingers[i]));}else{fingers[i].rec.began=0;fingers[i].rec.dx=0;fingers[i].rec.dy=0;}}}
int at_stick_dir_hold(uint8_t*held,float along,float radius,float engage_floor){float engage=radius*STICK_ENGAGE;if(engage<engage_floor)engage=engage_floor;if(*held){if(along<=radius*STICK_RELEASE)*held=0;}else if(along>engage)*held=1;return *held;}
float at_computer_counts_per_pixel(void){return 510.0f/(640.0f*0.4f);}
static void emit(AtOut*out,AtEventKind kind,int a,int b){if(out->n_events>=AT_MAX_EVENTS)return;out->ev[out->n_events].kind=kind;out->ev[out->n_events].a=a;out->ev[out->n_events].b=b;out->n_events++;}
static int button_hit(const AtButton*b,int x,int y){if(!b->visible||b->is_stick)return 0;if(b->text_only)return (float)x>=b->x&&(float)x<=b->x+b->w&&(float)y>=b->y&&(float)y<=b->y+b->h;float dx=(float)x-b->cx,dy=(float)y-b->cy,reach=b->radius*1.15f;return dx*dx+dy*dy<=reach*reach;}
static void assign_role(Finger*f,const AtFrame*in){f->assigned=1;f->role=ROLE_IGNORED;f->button=-1;f->aims=0;if(in->mode!=AT_MODE_PLAY)return;for(int i=0;i<in->n_buttons;i++){const AtButton*b=&in->buttons[i];if(button_hit(b,f->rec.x,f->rec.y)){f->role=ROLE_BUTTON;f->button=b->id;f->aims=b->aims;return;}}float dx=(float)f->rec.x-in->stick_cx,dy=(float)f->rec.y-in->stick_cy,near=in->stick_reach*2.8f;int zone=dx*dx+dy*dy<=near*near||((float)f->rec.x<(float)in->dw*0.42f&&(float)f->rec.y>(float)in->dh*0.30f);if(zone&&stick_finger<0){f->role=ROLE_STICK;stick_finger=(int)(f-fingers);stick_ox=(float)f->rec.x;stick_oy=(float)f->rec.y;}else f->role=ROLE_LOOK;}
void at_poll(const AtFrame*in,AtOut*out){
 memset(out,0,sizeof(*out));if(!in||in->dw<=0||in->dh<=0)return;
 if(!have_mode||in->mode!=last_mode){
  for(int i=0;i<n_wanted;i++)emit(out,AT_EV_BUTTON,wanted[i],0);
  n_wanted=0;memset(wanted,0,sizeof(wanted));
  for(int i=0;i<AT_MAX_FINGERS;i++)if(fingers[i].active){fingers[i].assigned=1;fingers[i].role=ROLE_IGNORED;fingers[i].button=-1;fingers[i].aims=0;}
  stick_finger=-1;memset(dir_held,0,sizeof(dir_held));last_look_x=last_look_y=0;look_frac_x=look_frac_y=0;last_mode=in->mode;have_mode=1;
  for(int i=0;i<AT_MAX_FINGERS;i++)if(fingers[i].active&&fingers[i].rec.began)fingers[i].assigned=0;
 }
 for(int i=0;i<AT_MAX_FINGERS;i++)if(fingers[i].active&&!fingers[i].assigned)assign_role(&fingers[i],in);
 if(in->mode!=AT_MODE_PLAY)return;
 int now_wanted[AT_MAX_BUTTONS],n_now=0;float raw_x=0,raw_y=0;
 for(int i=0;i<AT_MAX_FINGERS;i++){Finger*f=&fingers[i];if(!f->active)continue;
  if(f->role==ROLE_BUTTON&&f->button>=0){
   /* An ended finger releases in this poll if its press was already
    * emitted; only a down+up that arrived between polls (press never
    * emitted) is held one extra poll, so the tap is never lost. */
   if(!f->rec.ended||!f->down_sent){int seen=0;for(int j=0;j<n_now;j++)if(now_wanted[j]==f->button)seen=1;if(!seen&&n_now<AT_MAX_BUTTONS)now_wanted[n_now++]=f->button;f->down_sent=1;}
   if(f->aims){raw_x+=(float)f->rec.dx;raw_y+=(float)f->rec.dy;}}
  else if(f->role==ROLE_LOOK){raw_x+=(float)f->rec.dx;raw_y+=(float)f->rec.dy;}
 }
 for(int i=0;i<n_now;i++){int was=0;for(int j=0;j<n_wanted;j++)if(wanted[j]==now_wanted[i])was=1;if(!was)emit(out,AT_EV_BUTTON,now_wanted[i],1);}
 for(int i=0;i<n_wanted;i++){int still=0;for(int j=0;j<n_now;j++)if(now_wanted[j]==wanted[i])still=1;if(!still)emit(out,AT_EV_BUTTON,wanted[i],0);}
 memcpy(wanted,now_wanted,sizeof(now_wanted));n_wanted=n_now;
 float sens=in->sensitivity>0?in->sensitivity:1.0f;if(sens<0.2f)sens=0.2f;if(sens>3.0f)sens=3.0f;
 float sx=raw_x*0.75f+last_look_x*0.25f,sy=raw_y*0.75f+last_look_y*0.25f;last_look_x=raw_x;last_look_y=raw_y;
 float cpp=LOOK_COUNTS_PER_FULL_WIDTH/(float)in->dw*sens;
 float tx=sx*cpp+look_frac_x,ty=sy*cpp+look_frac_y;
 int mx=(int)tx,my=(int)ty;look_frac_x=tx-(float)mx;look_frac_y=ty-(float)my;
 if(mx||my)emit(out,AT_EV_MOUSE_MOVE,mx,my);
 if(stick_finger>=0){Finger*f=&fingers[stick_finger];
  if(f->active&&f->role==ROLE_STICK&&!f->rec.ended){
   float reach=in->stick_reach>1?in->stick_reach:1,div=sens;if(div<0.5f)div=0.5f;if(div>2.0f)div=2.0f;
   float eff=reach/div,vx=((float)f->rec.x-stick_ox)/eff,vy=((float)f->rec.y-stick_oy)/eff,len=sqrtf(vx*vx+vy*vy);
   if(len>1){vx/=len;vy/=len;}
   out->stick_active=1;out->stick_x=vx;out->stick_y=vy;out->stick_ox=stick_ox;out->stick_oy=stick_oy;out->stick_kx=vx*reach;out->stick_ky=vy*reach;
   out->stick_want[0]=(uint8_t)at_stick_dir_hold(&dir_held[0],-vy,1,0);
   out->stick_want[1]=(uint8_t)at_stick_dir_hold(&dir_held[1],vy,1,0);
   out->stick_want[2]=(uint8_t)at_stick_dir_hold(&dir_held[2],-vx,1,0);
   out->stick_want[3]=(uint8_t)at_stick_dir_hold(&dir_held[3],vx,1,0);
  }else memset(dir_held,0,sizeof(dir_held));
 }else memset(dir_held,0,sizeof(dir_held));
}
