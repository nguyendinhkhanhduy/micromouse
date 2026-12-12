#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
int main(int argc,char **argv){
 (void)argv;Nav_Init();
 RangeObstacle hits[]={{1200,670,50},{1400,1000,80}};
 assert(RangeObstacle_Stamp(hits));
 NavXY start={970,820},finish;
 assert(PathFollow_OuterFinish(path,start,hits,1,&finish)==PATH_OUTER_READY);
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 assert(n>2&&finish.x_mm==1585&&finish.y_mm==NAV_GOAL_Y_MM);
 unsigned crest=0;for(unsigned i=1;i<n;++i)if(q[i].y_mm>q[crest].y_mm)crest=i;
 assert(q[crest].y_mm>1000);
 if(argc>1)printf("{\"points\":[");
 for(unsigned i=0;i<n;++i){
  if(i>crest&&q[i].y_mm<=900)assert(q[i].x_mm>=1540);
  if(i){
   assert(Nav_SegmentClearFixed(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
   float dx=q[i].x_mm-q[i-1].x_mm,dy=q[i].y_mm-q[i-1].y_mm,d2=dx*dx+dy*dy;
   float t=d2?fmaxf(0,fminf(1,((hits[0].x_mm-q[i-1].x_mm)*dx+(hits[0].y_mm-q[i-1].y_mm)*dy)/d2)):0;
   assert(hypotf(q[i-1].x_mm+t*dx-hits[0].x_mm,q[i-1].y_mm+t*dy-hits[0].y_mm)>NAV_CLEARANCE_MM+50);
  }
  if(argc>1)printf("%s[%.6f,%.6f,%.8f,%.8f]",i?",":"",q[i].x_mm,q[i].y_mm,q[i].heading_rad,q[i].curvature);
 }
 if(argc>1)puts("]}");
 assert(PathFollow_OuterFinish(path,start,hits,2,&finish)==PATH_OUTER_BLOCKED);
 assert(PathFollow_OuterFinish(path,start,&(RangeObstacle){1210,580,50},1,&finish)==PATH_OUTER_NOT_APPLICABLE);
 assert(PathFollow_OuterFinish(path,(NavXY){NAN,820},hits,1,&finish)==PATH_OUTER_NOT_APPLICABLE);
 if(argc==1)puts("PASS: wide upper detour, outer finish lane, physical clearance and blocked-route rejection.");
 return 0;
}
