#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[2];
int main(void){
 Nav_Init();
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,1500));
 assert(!PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX+1U,1500));
 Nav_SetDynamic(63,17,1);
 NavXY start={1575,775},finish;
 assert(!Nav_SegmentClear(start.x_mm,start.y_mm,start.x_mm,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 assert(PathFollow_RollingFinish(path,start,-1.57079632679f,&finish));
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 assert(n>2&&fabsf(q[0].heading_rad+1.57079632679f)<.001f);
 assert(finish.y_mm==NAV_GOAL_Y_MM&&PathFollow_MinRadius()>=60);
 for(unsigned i=1;i<n;++i)
  assert(Nav_SegmentClear(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 PathFollower follower;
 assert(PathFollow_BindDetour(&follower));
 follower.aligning=0;follower.warning_only=follower.run_on=follower.finish_sprint=1;follower.speed_mm_s=10;
 PathFollow_StepTimed(&follower,path,2,(FollowPose){start.x_mm+2,start.y_mm,-1.57079632679f},2000,.02f);
 assert(!follower.fault&&follower.speed_mm_s>11);
 follower.finish_sprint=0;follower.speed_mm_s=10;PathFollow_SetFastZone(1);
 PathFollow_StepTimed(&follower,path,2,(FollowPose){start.x_mm+2,start.y_mm,-1.57079632679f},2000,.02f);
 assert(!follower.fault&&follower.speed_mm_s>11);
 PathFollow_SetFastZone(0);
 printf("%u %.6f %.1f\n",n,PathFollow_Length(),finish.x_mm);
 assert(!PathFollow_RollingFinish(path,(NavXY){700,900},0,&finish));
 assert(!PathFollow_RollingFinish(path,start,NAN,&finish));
 return 0;
}
