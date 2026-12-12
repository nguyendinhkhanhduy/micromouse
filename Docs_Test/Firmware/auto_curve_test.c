/* optional automatic curve speed. */
#include "path_follow.h"
#include "robot_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static NavCell path[512];
static uint16_t saved[NAV_CURVE_CAPACITY];
int main(void){
 Nav_Init();
 uint16_t n=0;
 assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,512,&n)==NAV_OK);
 uint16_t count=PathFollow_BuildTerminals(path,n);assert(count>100);
 const NavCurvePoint *q=PathFollow_Curve(&count);uint16_t *speed=Nav_CurveSpeeds(),*arc=Nav_CurveDistances();
 /* Range of the limits packet and of the setter. */
 assert(!PathFollow_SetLimits(1,600)&&!PathFollow_SetLimits(29,600)&&!PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX+1U,600));
 assert(!PathFollow_SetLimits(0,49)&&!PathFollow_SetLimits(0,1501)&&!PathFollow_SetLimits(150,49));
 /* The default fixed setting. */
 assert(PathFollow_SetLimits(150,600));
 memcpy(saved,speed,count*sizeof speed[0]);
 for(unsigned i=0;i<count;++i)if(fabsf(q[i].curvature)>PATH_GENTLE_CURVATURE)assert(speed[i]<=1500U);
 /* Automatic. */
 assert(PathFollow_SetLimits(PATH_CURVE_AUTO,600));
 unsigned faster=0,slower=0;
 for(unsigned i=0;i<count;++i){
  float k=fabsf(q[i].curvature);
  if(k>1e-6f){
   float yaw=PATH_CURVE_YAW_RAD_S/k,lateral=sqrtf(PATH_AUTO_LATERAL_ACCEL_MM_S2/k);
   assert(speed[i]<=(unsigned)floorf(fminf(yaw,lateral)*10)+0U);          /* yaw limit and lateral bound */
   if(k>PATH_GENTLE_CURVATURE)assert(speed[i]<=PATH_AUTO_CURVE_MAX_MM_S*10U); /* the 300 mm/s of the fixed range */
  }
  if(speed[i]>saved[i])++faster;if(speed[i]<saved[i])++slower;
 }
 printf("automatic vs fixed 150: %u points faster, %u slower of %u\n",faster,slower,count);
 assert(faster>0); /* the option is only useful if wide bends are no longer held at 150 */
 /* Tight bends are held by the yaw limit as before (R = 60 mm gives 82.5 mm/s). */
 for(unsigned i=0;i<count;++i)if(fabsf(q[i].curvature)>=1/62.0f)assert(speed[i]<=830U);
 /* Braking anticipates each slower point, same envelope formula as the fixed setting. */
 float reserve=PathFollow_BrakeRate()*PATH_BRAKE_RESPONSE_S;
 assert(speed[count-1]==0);
 for(unsigned i=count-1;i>0;--i){
  float next=speed[i]/10.0f+reserve,limit=sqrtf(next*next+.2f*PathFollow_BrakeRate()*(arc[i]-arc[i-1]))-reserve;
  assert(speed[i-1]<=(uint16_t)floorf(limit*10));
 }
 /* The brake rate follows the setting (it also sets the obstacle stop reserve). */
 assert(PathFollow_BrakeRate()==600.0f);
 assert(PathFollow_SetLimits(PATH_CURVE_AUTO,300)&&PathFollow_BrakeRate()==300.0f);
 /* A lower brake rate starts the slowdown earlier than a higher one. */
 uint16_t low[NAV_CURVE_CAPACITY];memcpy(low,speed,count*sizeof speed[0]);
 assert(PathFollow_SetLimits(PATH_CURVE_AUTO,1500));
 for(unsigned i=0;i<count;++i)assert(low[i]<=speed[i]+1U); /* 0.1 mm/s of float rounding */
 /* Back to the fixed default: identical profile, nothing left over from automatic. */
 assert(PathFollow_SetLimits(150,600));
 assert(memcmp(saved,speed,count*sizeof speed[0])==0);
 /* A fixed setting still caps every bend, scaled yaw limits included. */
 assert(PathFollow_SetLimits(60,400));
 for(unsigned i=0;i<count;++i)if(fabsf(q[i].curvature)>PATH_GENTLE_CURVATURE)assert(speed[i]<=600U);
 assert(PathFollow_SetLimits(300,400));
 for(unsigned i=0;i<count;++i)if(fabsf(q[i].curvature)>1e-6f)assert(speed[i]<=(unsigned)floorf(PATH_CURVE_YAW_RAD_S*2.0f/fabsf(q[i].curvature)*10)+0U);
 assert(PathFollow_SetLimits((uint32_t)PATH_CURVE_MAX_MM_S,(uint32_t)PATH_STRAIGHT_ACCEL_MM_S2));
 assert(memcmp(saved,speed,count*sizeof speed[0])==0);
 puts("PASS: automatic curve speed inside yaw/lateral/300 bounds, braking anticipation, fixed 30..300 and default unchanged.");
 return 0;
}
