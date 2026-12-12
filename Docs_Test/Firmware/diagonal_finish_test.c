#include "path_follow.h"
#include "obstacle_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
int main(void){
 Nav_Init();
 RangeObstacle hit={1210,580,OBSTACLE_MODEL_RADIUS_MM};
 assert(RangeObstacle_Stamp(&hit));
 NavXY start={1050,780},finish;
 assert(PathFollow_DiagonalFinish(path,start,atan2f(-130,290),&hit,1,&finish));
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 float length=PathFollow_Length();
 /* the wider lane beside (145,45) adds about 90 mm. */
 assert(n>2&&length<1500&&finish.x_mm==1585&&finish.y_mm==NAV_GOAL_Y_MM);
 printf("{\"length\":%.6f,\"points\":[",length);
 for(unsigned i=0;i<n;++i){
  assert(q[i].y_mm<=start.y_mm+.01f);
  if(i){
   assert(Nav_SegmentClearFixed(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
   float dx=q[i].x_mm-q[i-1].x_mm,dy=q[i].y_mm-q[i-1].y_mm,d2=dx*dx+dy*dy;
   float t=d2>0?fmaxf(0,fminf(1,((hit.x_mm-q[i-1].x_mm)*dx+(hit.y_mm-q[i-1].y_mm)*dy)/d2)):0;
   assert(hypotf(q[i-1].x_mm+t*dx-hit.x_mm,q[i-1].y_mm+t*dy-hit.y_mm)>NAV_CLEARANCE_MM+hit.radius_mm);
  }
  printf("%s[%.6f,%.6f,%.8f,%.8f,%u]",i?",":"",q[i].x_mm,q[i].y_mm,q[i].heading_rad,q[i].curvature,q[i].source);
 }
 puts("]}");
 /* a horizontal departure used to fail the direct-entry heading gate. */
 Nav_Init();assert(RangeObstacle_Stamp(&hit));
 start=(NavXY){900,820};
 assert(PathFollow_DiagonalFinish(path,start,0,&hit,1,&finish));
 q=PathFollow_Curve(&n);
 assert(n>2&&fabsf(q[0].heading_rad)<.0001f);
 for(unsigned i=1;i<n;++i){
  assert(Nav_SegmentClearFixed(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
  float dx=q[i].x_mm-q[i-1].x_mm,dy=q[i].y_mm-q[i-1].y_mm,d2=dx*dx+dy*dy;
  float t=d2>0?fmaxf(0,fminf(1,((hit.x_mm-q[i-1].x_mm)*dx+(hit.y_mm-q[i-1].y_mm)*dy)/d2)):0;
  assert(hypotf(q[i-1].x_mm+t*dx-hit.x_mm,q[i-1].y_mm+t*dy-hit.y_mm)>NAV_CLEARANCE_MM+hit.radius_mm);
 }
 start=(NavXY){1050,780};
 RangeObstacle blocked[2]={hit,{1170,710,50}};
 assert(!PathFollow_DiagonalFinish(path,start,atan2f(-130,290),blocked,2,&finish));
 assert(!PathFollow_DiagonalFinish(path,start,NAN,&hit,1,&finish));
 /* The precise-circle override is scoped to that attempt. */
 Nav_Init();uint16_t raw=0;
 assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&raw)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,raw)>2);
 return 0;
}
