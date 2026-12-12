#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static uint16_t curved_profile[NAV_CURVE_CAPACITY];
int main(void){
 Nav_Init();uint16_t raw=0;
 assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&raw)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,raw)>2);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 assert(!PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX+1U,PATH_LIMIT_ACCEL_MAX));
 uint16_t n;const NavCurvePoint *points=PathFollow_Curve(&n);
 const uint16_t *speeds=Nav_CurveSpeeds();
 unsigned bends=0;
 for(unsigned i=0;i<n;++i){
  curved_profile[i]=speeds[i];
  if(fabsf(points[i].curvature)>.001f)++bends;
 }
 assert(bends>10&&speeds[n-1]==0&&speeds[0]>0);
 /* The curvature transition must fit the same yaw slew used by steering. */
 for(unsigned i=1;i<n;++i){
  float delta=fabsf(points[i].curvature-points[i-1].curvature);
  float span=(Nav_CurveDistances()[i]-Nav_CurveDistances()[i-1])*.1f;
  if(span>0&&delta>1e-6f)assert(speeds[i]<=floorf(sqrtf(PATH_CRUISE_YAW_SLEW_RAD_S2*span/delta)*10));
 }
 for(unsigned i=0;i<n;++i)Nav_SmoothWorkspace()->points[i].curvature=0;
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 for(unsigned i=0;i<n;++i)assert(speeds[i]>=curved_profile[i]);
 puts("PASS: high-speed steering and the curvature-transition envelope share a yaw response bound.");
 return 0;
}
