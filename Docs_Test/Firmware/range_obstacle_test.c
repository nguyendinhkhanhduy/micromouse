#include "range_obstacle.h"
#include "obstacle_geometry.h"
#include "path_follow.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
int main(void){
 RangeObstacle h[4];
 for(unsigned i=0;i<4;++i)assert(RangeObstacle_Project(i,(NavXY){900,900},0,200,200,&h[i]));
 assert(h[0].y_mm<h[1].y_mm&&h[1].y_mm<900&&h[2].y_mm>900&&h[3].y_mm>h[2].y_mm);
 assert(fabsf(h[0].x_mm-h[3].x_mm)<.001f&&fabsf(h[1].x_mm-h[2].x_mm)<.001f);
 RangeObstacle close;
 assert(RangeObstacle_Project(1,(NavXY){0,0},0,58,58,&close));
 assert(fabsf(hypotf(close.x_mm,close.y_mm)-118)<.001f);
 assert(fabsf(close.radius_mm-10)<.001f);
 RangeObstacle r;assert(RangeObstacle_Project(1,(NavXY){0,0},1.57079632679f,200,200,&r));
 assert(r.x_mm>0&&r.y_mm>0&&fabsf(r.x_mm+h[1].y_mm-900)<.01f);
 assert(!RangeObstacle_Project(4,(NavXY){0},0,200,200,&r));
 assert(!RangeObstacle_Project(0,(NavXY){NAN,0},0,200,200,&r));
 assert(!RangeObstacle_Project(0,(NavXY){0},NAN,200,200,&r));
 assert(!RangeObstacle_Project(0,(NavXY){0},0,0,0,&r));
 assert(!RangeObstacle_Project(0,(NavXY){0},0,150,200,&r));
 assert(!RangeObstacle_Project(0,(NavXY){0},0,451,451,&r));
 /* Edge-of-beam echo of the fixed box at (1450,450). */
 RangeObstacle_Project(1,(NavXY){1157,723},-24.1f*3.14159265f/180,274,274,&r);
 assert(!Nav_NearFixed(r.x_mm,r.y_mm,20));
 assert(RangeObstacle_Known(1,(NavXY){1157,723},-24.1f*3.14159265f/180,274,15));
 assert(!RangeObstacle_Known(1,(NavXY){1157,723},-24.1f*3.14159265f/180,150,15));
 Nav_Init();uint32_t epoch=Nav_RouteEpoch();
 assert(!RangeObstacle_Stamp(&(RangeObstacle){NAN,0,20})&&epoch==Nav_RouteEpoch());
 /* J5 points east. A mapped patch touches the upper edge of its beam at 400 mm, well away from the axis. */
 const float east=.2181661565f;
 assert(!RangeObstacle_KnownDynamic(1,(NavXY){500,500},east,200));
 assert(RangeObstacle_Stamp(&(RangeObstacle){755,543,5}));
 assert(!Nav_NearDynamic(760,500,OBSTACLE_KNOWN_MARGIN_MM));
 assert(RangeObstacle_KnownDynamic(1,(NavXY){500,500},east,200));
 assert(!RangeObstacle_KnownDynamic(1,(NavXY){500,500},east,120));
 assert(!RangeObstacle_KnownDynamic(1,(NavXY){500,500},east-.55f,200));
 Nav_ClearDynamic();
 assert(!Nav_NearDynamic(760,543,1000)); /* no measured cells: nothing is near */
 /* Put a measured patch across the known-good preferred route. */
 uint16_t n=0;assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,n)>2);
 uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);NavXY hit={q[c*29/100].x_mm,q[c*29/100].y_mm};
 assert(RangeObstacle_Stamp(&(RangeObstacle){hit.x_mm,hit.y_mm,25}));
 (void)PathFollow_Curve(&c);assert(c==0); /* shared-arena epoch invalidation */
 epoch=Nav_RouteEpoch();assert(!RangeObstacle_Stamp(&(RangeObstacle){hit.x_mm,hit.y_mm,25})&&epoch==Nav_RouteEpoch());
 assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildDetour(path,n,(NavXY){NAV_START_X_MM,NAV_TERMINAL_Y_MM})>2);
 q=PathFollow_Curve(&c);assert(c>2&&fabsf(q[0].x_mm-NAV_START_X_MM)<.01f&&fabsf(q[0].y_mm-NAV_TERMINAL_Y_MM)<.01f);
 assert(fabsf(q[c-1].x_mm-NAV_GOAL_X_MM)<.01f&&fabsf(q[c-1].y_mm-NAV_GOAL_Y_MM)<.01f);
 for(unsigned i=1;i<c;++i)assert(Nav_SegmentClear(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 PathFollower f;assert(PathFollow_BindDetour(&f));
 PathFollow_StepTimed(&f,path,n,(FollowPose){q[0].x_mm,q[0].y_mm,q[0].heading_rad},30,.02f);assert(!f.fault);
 /* Replan from a real interior pose with a sub-cell offset. */
 NavXY start={q[c/3].x_mm,q[c/3].y_mm};
 assert(Nav_Plan((NavCell){(uint8_t)(start.x_mm/25),(uint8_t)(start.y_mm/25)},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildDetour(path,n,start)>2);q=PathFollow_Curve(&c);
 assert(hypotf(q[0].x_mm-start.x_mm,q[0].y_mm-start.y_mm)<.001f);
 /* Already past the exit grid cell. */
 path[0]=path[1]=(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y};
 assert(PathFollow_BuildDetour(path,2,(NavXY){NAV_GOAL_X_MM,20})>2);
 q=PathFollow_Curve(&c);for(unsigned i=1;i<c;++i)assert(q[i].y_mm<=q[i-1].y_mm+.001f);
 /* Echoes of a fixed block reveal the pose error along the ray only. */
 {
  NavXY off={0,0};
  /* Block (850,1000), face X=800: facing it squarely with J6 from X=590. */
  float yaw=-12.5f*3.14159265f/180;
  for(int k=0;k<60;++k)assert(RangeObstacle_Align(2,(NavXY){590,1000},yaw,150-20,&off)||k);
  assert(fabsf(off.x_mm-20)<2&&fabsf(off.y_mm)<2);
  NavXY was=off;
  assert(!RangeObstacle_Align(2,(NavXY){590,1000},yaw,60,&off)); /* something else in front */
  assert(!RangeObstacle_Align(2,(NavXY){1100,520},yaw,150,&off));
  assert(was.x_mm==off.x_mm&&was.y_mm==off.y_mm);
  for(int k=0;k<200;++k)(void)RangeObstacle_Align(2,(NavXY){590,1000},yaw,90,&off);
  assert(hypotf(off.x_mm,off.y_mm)<=40.01f);
 }
 /* Upper-edge fixed blocks keep the wide margin with the tight one requested; other fixed blocks are unchanged. */
 assert(Nav_NearFixed(1250,765,20)&&Nav_NearFixed(1150,1065,20));
 assert(!Nav_NearFixed(1250,745,20)&&!Nav_NearFixed(1150,1045,20));
 assert(!Nav_NearFixed(1450,365,20)&&Nav_NearFixed(1450,365,45));
 puts("PASS: four sensor angles, invalid/uncertain readings, persistent occupied patches, curve invalidation and swept-clear A* detours from actual poses.");
}
