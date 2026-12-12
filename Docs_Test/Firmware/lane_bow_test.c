/* A finish lane beside (175,25) bows away from it, for detours built from A*. */
#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static float At(float y){
 uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);
 for(unsigned i=1;i<c;++i)if((q[i-1].y_mm-y)*(q[i].y_mm-y)<=0)return q[i].x_mm;
 return -1;
}
int main(void){
 uint16_t n=0,c;Nav_Init();
 NavXY start={1300,1000};
 assert(Nav_Plan((NavCell){52,40},(NavCell){63,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 NavXY end={63.5f*NAV_CELL_MM,NAV_GOAL_Y_MM};
 assert(PathFollow_BuildRejoin(path,n,start,end,NAV_ROUTE_GUIDES)>=2);
 const NavCurvePoint *q=PathFollow_Curve(&c);
 float gap=1e9f;
 for(unsigned i=0;i<c;++i){
  assert(q[i].y_mm<0||Nav_SegmentClear(q[i].x_mm,q[i].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
  float dx=fmaxf(fmaxf(1700-q[i].x_mm,0),q[i].x_mm-1800),dy=fmaxf(fmaxf(200-q[i].y_mm,0),q[i].y_mm-300);
  gap=fminf(gap,hypotf(dx,dy));
 }
 printf("x at y=420 %.0f, y=300 %.0f, y=180 %.0f; gap to (175,25) %.0f mm; end %.0f\n",At(420),At(300),At(180),gap,q[c-1].x_mm);
 assert(At(300)<=1572&&At(300)>=1550&&gap>115&&fabsf(q[c-1].x_mm-end.x_mm)<.5f);
 return 0;
}
