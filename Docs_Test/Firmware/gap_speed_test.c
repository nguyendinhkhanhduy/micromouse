/* Speed by room: the profile slows in narrow places from x >= 900 mm, leaves the rest alone, and the follower still reaches the goal. */
#include "path_follow.h"
#include "robot_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static float plain[NAV_CURVE_CAPACITY];
int main(void){
 uint16_t n=0,count;Nav_Init();
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 assert(PathFollow_BuildTerminals(path,n)>=2);
 const NavCurvePoint *q=PathFollow_Curve(&count);
 for(unsigned i=0;i<count;++i)plain[i]=Nav_CurveSpeeds()[i]*.1f;
 PathFollow_SetGapSpeed(1);
 assert(PathFollow_BuildTerminals(path,n)>=2);
 q=PathFollow_Curve(&count);
 float least=1e9f,most=0;
 for(unsigned i=0;i<count;++i){
  float v=Nav_CurveSpeeds()[i]*.1f;
  assert(v<=plain[i]+.1f); /* never faster than before */
  if(q[i].x_mm>=PATH_GAP_X0_MM&&q[i].y_mm>0){
   assert(v<=PATH_GAP_SPEED_MM_S+.1f);
   least=fminf(least,v);most=fmaxf(most,v);
  }
 }
 printf("from x>=900: %.0f to %.0f mm/s\n",least,most);
 assert(least>=PATH_GAP_SPEED_MM_S*PATH_GAP_NARROW_FACTOR-1&&least<400&&most>450);
 PathFollower f;PathFollow_ResetTerminals(&f);f.warning_only=f.run_on=1;
 FollowPose p={NAV_START_X_MM,NAV_TERMINAL_Y_MM,ROBOT_PI*.5f};
 float vl=0,vr=0,fast=0,error=0;unsigned steps=0;
 for(;steps<30000&&!f.done&&!f.fault;++steps){
  PathFollow_ObserveWheels(&f,vl,vr);
  PathFollow_StepSpeed(&f,path,n,p,65535);
  float blend=.02f/.08f;vl+=blend*(f.left_mm_s-vl);vr+=blend*(f.right_mm_s-vr);
  float ds=(vl+vr)*.01f,da=(vr-vl)/ROBOT_TRACK_WIDTH_MM*.02f;
  p.x_mm+=ds*cosf(p.yaw_rad+da*.5f);p.y_mm+=ds*sinf(p.yaw_rad+da*.5f);p.yaw_rad=remainderf(p.yaw_rad+da,2*ROBOT_PI);
  if(p.x_mm>=PATH_GAP_X0_MM+100&&p.y_mm>0){fast=fmaxf(fast,(vl+vr)*.5f);error=fmaxf(error,f.tracking_error_mm);}
 }
 printf("sim: %.1f s, peak %.0f mm/s and tracking error %.1f mm beyond x=1000, end %.0f/%.0f\n",steps*.02f,fast,error,p.x_mm,p.y_mm);
 assert(f.done&&!f.fault&&fast<=PATH_GAP_SPEED_MM_S+20);
 /* Off again: the old profile returns. */
 PathFollow_SetGapSpeed(0);assert(PathFollow_BuildTerminals(path,n)>=2);
 for(unsigned i=0;i<count;++i)assert(fabsf(Nav_CurveSpeeds()[i]*.1f-plain[i])<.2f);
 return 0;
}
