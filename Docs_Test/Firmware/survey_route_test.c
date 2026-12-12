/* Survey route (mode P): geometry through squares 4-5 and a closed-loop run. */
#include "path_follow.h"
#include "robot_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static float RectDistance(float x,float y,float x0,float y0,float x1,float y1){
 float dx=fmaxf(fmaxf(x0-x,0),x-x1),dy=fmaxf(fmaxf(y0-y,0),y-y1);return hypotf(dx,dy);
}
int main(void){
 uint16_t n=0,count;Nav_Init();
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,n)>=2);
 const NavCurvePoint *q=PathFollow_Curve(&count);
 assert(fabsf(q[count-1].x_mm-NAV_GOAL_X_MM)<.1f); /* default route unchanged */
 PathFollow_SetSurveyRoute(1);
 assert(PathFollow_BuildTerminals(path,n)>=2);
 q=PathFollow_Curve(&count);
 assert(fabsf(q[count-1].x_mm-1587)<.1f&&fabsf(q[count-1].y_mm-NAV_GOAL_Y_MM)<.1f);
 float length=0,gap=1e9f;uint8_t passage=0;
 for(unsigned i=1;i<count;++i){
  length+=hypotf(q[i].x_mm-q[i-1].x_mm,q[i].y_mm-q[i-1].y_mm);
  float x=q[i].x_mm,y=q[i].y_mm;
  if(x>1400&&x<1500&&fabsf(y-290)<10)passage=1; /* between (145,45) and (145,15) */
  if(y<0)continue;
  /* Straight down the lane until past the block at (145,45): no early turn. */
  if(x>1250&&x<1400&&y>=370&&y<=420)assert(fabsf(x-1282)<1);
  assert(RectDistance(x,y,1400,400,1500,500)>105);
  gap=fminf(gap,RectDistance(x,y,600,0,1200,600));
  for(unsigned k=0;k<17;++k){
   float ox=nav_fixed_obstacles[k].x_cm*10.0f,oy=nav_fixed_obstacles[k].y_cm*10.0f;
   gap=fminf(gap,RectDistance(x,y,ox-50,oy-50,ox+50,oy+50));
  }
 }
 printf("survey route %.0f mm, min radius %.0f mm, min gap to blocks %.1f mm\n",length,PathFollow_MinRadius(),gap);
 assert(passage&&gap>77.9f&&PathFollow_MinRadius()>=60);
 assert(length<64*60); /* fits the 64 survey steps, one per 60 mm */
 PathFollower f;PathFollow_ResetTerminals(&f);f.warning_only=1;
 FollowPose p={NAV_START_X_MM,NAV_TERMINAL_Y_MM,ROBOT_PI*.5f};
 float vl=0,vr=0,error=0;unsigned steps=0,records=1;float lx=p.x_mm,ly=p.y_mm;
 for(;steps<30000&&!f.done&&!f.fault;++steps){
  PathFollow_StepSpeed(&f,path,n,p,150);
  error=fmaxf(error,f.tracking_error_mm);
  float blend=.02f/.08f;vl+=blend*(f.left_mm_s-vl);vr+=blend*(f.right_mm_s-vr);
  float ds=(vl+vr)*.5f*.02f,da=(vr-vl)/ROBOT_TRACK_WIDTH_MM*.02f;
  p.x_mm+=ds*cosf(p.yaw_rad+da*.5f);p.y_mm+=ds*sinf(p.yaw_rad+da*.5f);p.yaw_rad=remainderf(p.yaw_rad+da,2*ROBOT_PI);
  if(hypotf(p.x_mm-lx,p.y_mm-ly)>=60){++records;lx=p.x_mm;ly=p.y_mm;}
 }
 printf("sim end %.1f/%.1f, max tracking error %.1f mm, %.1f s, %u survey steps\n",p.x_mm,p.y_mm,error,steps*.02f,records);
 assert(f.done&&!f.fault&&records<=64&&error<30);
 assert(hypotf(p.x_mm-1587,p.y_mm-NAV_GOAL_Y_MM)<10);
 PathFollow_SetSurveyRoute(0);
 assert(PathFollow_BuildTerminals(path,n)>=2);
 q=PathFollow_Curve(&count);assert(fabsf(q[count-1].x_mm-NAV_GOAL_X_MM)<.1f);
 return 0;
}
