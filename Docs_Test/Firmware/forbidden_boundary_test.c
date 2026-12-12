#include "path_follow.h"
#include "range_obstacle.h"
#include <assert.h>
#include <stdio.h>
static NavCell path[NAV_CELLS];
int main(int argc,char **argv){
 (void)argv;Nav_Init();
 assert(Nav_SegmentClearFixed(1201,653,1201,653,NAV_CLEARANCE_MM));
 assert(Nav_SegmentClearFixed(1100,601,1150,601,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClearFixed(1100,599,1150,599,NAV_CLEARANCE_MM));
 assert(Nav_SegmentClearFixed(1201,350,1201,400,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClearFixed(1199,350,1199,400,NAV_CLEARANCE_MM));
 assert(!Nav_ForbiddenSegmentClear(1000,613,1200,613,17));
 assert(Nav_ForbiddenSegmentClear(1000,613,1200,613,0));
 assert(!Nav_IsBlocked(44,24)&&Nav_IsBlocked(44,23));
 assert(!Nav_IsBlocked(23,4)&&Nav_IsBlocked(24,4));
 assert(!Nav_SegmentClearFixed(1594,250,1594,250,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClearFixed(1250,718,1250,718,NAV_CLEARANCE_MM));
 if(argc>1){
  printf("{\"cells\":[");
  const int dx[]={1,0,1,-1},dy[]={0,1,1,1};
  for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
   unsigned mask=Nav_IsBlocked(x,y)?1:0;
   for(unsigned k=0;k<4;++k)if(!Nav_CanStep(x,y,x+dx[k],y+dy[k]))mask|=2U<<k;
   printf("%s%u",x||y?",":"",mask);
  }
  printf("]}\n");
 }
 RangeObstacle hit={1405,615,50};assert(RangeObstacle_Stamp(&hit));
 uint16_t n=0;NavXY finish;
 assert(Nav_PlanToExit((NavCell){48,26},path,NAV_CELLS,&n)==NAV_OK);
 assert(PathFollow_QuickFinish(path,(NavCell){48,26},(NavXY){1201,653},&finish));
 uint16_t count;const NavCurvePoint *q=PathFollow_Curve(&count);
 for(unsigned i=1;i<count;++i)
  assert(Nav_SegmentClear(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 assert(finish.y_mm==NAV_GOAL_Y_MM);
 if(argc==1)puts("PASS: forbidden centreline boundary, fixed-box clearance, curve allowance and screenshot exit route.");
 return 0;
}
