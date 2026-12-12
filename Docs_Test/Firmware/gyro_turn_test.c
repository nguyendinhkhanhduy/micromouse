#include "path_follow.h"
#include "robot_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
int main(void){
 Nav_Init();uint16_t raw=0;
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&raw)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,raw)>2);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 PathFollow_SetFastZone(0);
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 unsigned left=0,right=0;
 for(unsigned i=3;i+30<n;i+=3){
  float k=q[i].curvature;if(fabsf(k)<PATH_GENTLE_CURVATURE)continue;
  for(unsigned inside=0;inside<2;++inside){
   float cross=copysignf(6,k)*(inside?1:-1);
   FollowPose p={q[i].x_mm-cross*sinf(q[i].heading_rad),q[i].y_mm+cross*cosf(q[i].heading_rad),q[i].heading_rad};
   PathFollower base;PathFollow_ResetTerminals(&base);
   base.aligning=0;base.warning_only=base.run_on=1;base.curve_index=(uint16_t)i;
   base.speed_mm_s=300;base.omega=copysignf(2,k);
   PathFollow_ObserveWheels(&base,300,300);
   PathFollower normal=base,lagging=base,overturning=base;
   PathFollow_ObserveYawRate(&normal,NAN);
   PathFollow_ObserveYawRate(&lagging,0);
   PathFollow_ObserveYawRate(&overturning,copysignf(10,k));
   PathFollow_StepTimed(&normal,path,raw,p,1000,.02f);
   PathFollow_StepTimed(&lagging,path,raw,p,1000,.02f);
   PathFollow_StepTimed(&overturning,path,raw,p,1000,.02f);
   assert(!normal.fault&&!lagging.fault&&!overturning.fault);
   assert(normal.yaw_compensation_rad_s==0&&overturning.yaw_compensation_rad_s==0);
   assert(fabsf(lagging.yaw_compensation_rad_s)<=PATH_TURN_LAG_MAX_RAD_S);
   if(inside)assert(lagging.yaw_compensation_rad_s==0);
   if(fabsf(lagging.yaw_compensation_rad_s)>1e-5f){
    assert(lagging.yaw_compensation_rad_s*lagging.curvature>0);
    assert((lagging.omega-normal.omega)*lagging.curvature>=-1e-5f);
    if(lagging.curvature>0)++left;else ++right;
   }
  }
 }
 assert(left&&right);
 PathFollower f;PathFollow_ResetTerminals(&f);
 PathFollow_ObserveYawRate(&f,INFINITY);assert(!f.yaw_feedback_valid);
 puts("PASS: bounded turn compensation in both directions; none for inside error, over-rotation or invalid gyro.");
 return 0;
}
