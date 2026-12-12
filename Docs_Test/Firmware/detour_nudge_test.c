/* Compare a single control tick from the same simulated detour. */
#define LOCKED_REFLEX_LIB
#include "locked_reflex_test.c"
#undef main
static float WheelDifference(int sensor,int both,float *mean){
 float x,y;
 Lock(&x,&y);
 for(unsigned j=0;j<1000;++j){
  FollowPose p=nav_run.pose;
  if(nav_run.left_target>100&&fabsf(nav_run.right_target-nav_run.left_target)<5&&
     Nav_SegmentClear(p.x_mm,p.y_mm,p.x_mm+100*cosf(p.yaw_rad),p.y_mm+100*sinf(p.yaw_rad),90))break;
  Advance();assert(nav_run.phase==NAV_RUN_TRACKING&&j<999);
 }
 uint32_t epoch=Nav_RouteEpoch();
 assert(!NavRun_WantsScan());
 if(sensor>=0)Shot((unsigned)sensor,45,1);
 if(both)Shot(3,90,1);
 Advance();
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch);
 *mean=(nav_run.right_target+nav_run.left_target)*.5f;
 return nav_run.right_target-nav_run.left_target;
}
int main(void){
 Start();To(750);
 FollowPose p=nav_run.pose;
 float yaw=10*ROBOT_PI/180;
 Place(p.x_mm,p.y_mm,10);Shot(1,290,1);
 assert(nav_run.phase==NAV_RUN_TRACKING);
 /* A small range change alone must not lock the object. */
 Place(p.x_mm+20*cosf(yaw),p.y_mm+20*sinf(yaw),10);Shot(1,270,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.confidence_samples==0);
 Place(p.x_mm+35*cosf(yaw),p.y_mm+35*sinf(yaw),10);
 float left_before=left,right_before=right;
 Shot(1,255,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.confidence_samples==2&&nav_run.replan_result==5);
 assert(left_before&&right_before&&left==left_before&&right==right_before);
 /* A side echo can land inside the same-block gate on either side of the detour. */
 for(unsigned s=0;s<=3;s+=3){
  Start();To(1100);Shot(1,55,1);Settle();Shot(1,55,1);Shot(1,55,1);
  assert(nav_run.phase==NAV_RUN_REPLANNING);
  for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
  assert(nav_run.phase==NAV_RUN_TRACKING);
  float ax=nav_run.obstacle_x_mm,ay=nav_run.obstacle_y_mm;
  Place(ax-160,ay+(s==0?40:-150),0);
  uint32_t epoch=Nav_RouteEpoch();
  unsigned replans=nav_run.replans;
  for(int sample=0;sample<4;++sample)Shot(s,55,1);
  assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch&&nav_run.replans==replans);
 }
 float mean,v;
 float base=WheelDifference(-1,0,&mean);
 for(int sensor=0;sensor<4;++sensor){
  assert(fabsf(WheelDifference(sensor,0,&v)-base)<.01f);
  assert(fabsf(v-mean)<.01f);
 }
 assert(fabsf(WheelDifference(0,1,&v)-base)<.01f);
 puts("PASS: finish sprint ignores close echoes from all four ports and follows the planned wheel targets.");
}
