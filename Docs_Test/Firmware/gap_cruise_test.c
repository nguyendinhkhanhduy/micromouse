#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static uint16_t slower[NAV_CURVE_CAPACITY];
int main(void){
 Nav_Init();uint16_t n,count;
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 PathFollow_SetGapSpeed(1);PathFollow_SetGapCruise(600);
 assert(PathFollow_BuildTerminals(path,n)>2);
 const NavCurvePoint *q=PathFollow_Curve(&count);
 for(unsigned i=0;i<count;++i)slower[i]=Nav_CurveSpeeds()[i];
 PathFollow_SetGapCruise(900);unsigned faster=0;
 for(unsigned i=0;i<count;++i){
  uint16_t v=Nav_CurveSpeeds()[i];
  assert(v>=slower[i]);
  if(q[i].x_mm>=900&&q[i].y_mm>0){assert(v<=9000);if(v>slower[i]+100)++faster;}
 }
 assert(faster>10&&Nav_CurveSpeeds()[count-1]==0);
 PathFollow_SetGapCruise(600);
 for(unsigned i=0;i<count;++i)assert(Nav_CurveSpeeds()[i]==slower[i]);
 PathFollow_SetGapCruise(65535);
 for(unsigned i=0;i<count;++i)assert(Nav_CurveSpeeds()[i]>=slower[i]);
 assert(Nav_CurveSpeeds()[count-1]==0);
 puts("PASS: requested detour cruise raises the room profile, preserves goal braking and handles maximum request.");
 return 0;
}
