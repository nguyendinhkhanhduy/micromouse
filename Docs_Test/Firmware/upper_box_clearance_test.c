#include "path_follow.h"
#include "range_obstacle.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[NAV_CELLS];
int main(void){
 Nav_Init();
 /* use the standard 78 mm body clearance around the upper box. */
 assert(Nav_SegmentClearFixed(1100,1000,1200,1000,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClearFixed(1150,1022,1150,1022,NAV_CLEARANCE_MM));
 assert(Nav_SegmentClearFixed(1150,1020,1150,1020,NAV_CLEARANCE_MM));
 assert(!Nav_IsBlocked(46,40));
 /* Planning padding keeps the measured map dimensions available to ToF. */
 assert(nav_fixed_obstacles[12].x_cm==115&&nav_fixed_obstacles[12].y_cm==115);
 assert(nav_map_info.obstacle_size_cm==10);
 uint16_t count=0;
 assert(Nav_PlanToExit((NavCell){42,31},path,NAV_CELLS,&count)==NAV_OK);
 for(unsigned i=1;i<count;++i)
  assert(Nav_SegmentClearFixed((path[i-1].x+.5f)*25,(path[i-1].y+.5f)*25,
                              (path[i].x+.5f)*25,(path[i].y+.5f)*25,NAV_CLEARANCE_MM));
 RangeObstacle hit={1210,580,50};NavXY finish;
 assert(RangeObstacle_Stamp(&hit));
 assert(PathFollow_DiagonalFinish(path,(NavXY){1050,780},atan2f(-130,290),&hit,1,&finish));
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 for(unsigned i=1;i<n;++i){
  assert(Nav_SegmentClearFixed(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 }
 printf("PASS: standard upper-box clearance, physical ToF faces, planned and smoothed exit route (%u points).\n",n);
 return 0;
}
