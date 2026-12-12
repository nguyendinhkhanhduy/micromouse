#include "range_obstacle.h"
#include "obstacle_geometry.h"
#include <assert.h>
#include <stdio.h>
int main(void){
 Nav_Init();
 const NavXY axle={900,650},offset={0,-40};
 const float yaw=20.0f*3.14159265359f/180;
 RangeObstacle hit;
 assert(RangeObstacle_Project(1,axle,yaw,290,290,&hit));
 assert(!Nav_NearFixed(hit.x_mm,hit.y_mm,OBSTACLE_FIXED_MARGIN_MM));
 assert(RangeObstacle_Known(1,axle,yaw,290,OBSTACLE_FIXED_MARGIN_MM));
 assert(!RangeObstacle_Known(1,(NavXY){900,610},yaw,290,OBSTACLE_FIXED_MARGIN_MM));
 assert(RangeObstacle_KnownAligned(1,axle,yaw,290,OBSTACLE_FIXED_MARGIN_MM,offset));
 /* A substantially nearer return is still unexplained, in either frame. */
 assert(!RangeObstacle_KnownAligned(1,axle,yaw,150,OBSTACLE_FIXED_MARGIN_MM,offset));
 /* Every connector shares the same ray geometry. */
 const float angles[]={-1.00356432f,-.2181661565f,.2181661565f,1.00356432f};
 for(unsigned sensor=0;sensor<4;++sensor){
  float heading=.130899694f-angles[sensor];
  assert(RangeObstacle_KnownAligned(sensor,axle,heading,290,45,offset));
  assert(!RangeObstacle_KnownAligned(sensor,axle,heading,150,45,offset));
 }
 puts("PASS: stale alignment preserves fixed 125,85 beam-edge matches; nearer returns remain unknown.");
 return 0;
}
