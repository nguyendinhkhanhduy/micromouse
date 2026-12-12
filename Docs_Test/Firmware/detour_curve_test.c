/* detour curves after an obstacle. */
#include "path_follow.h"
#include "robot_geometry.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
static NavCell path[NAV_CELLS>1024?1024:NAV_CELLS];
static void Block(float cx,float cy){
 Nav_ClearDynamic();
 for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x)
  if(fabsf((x+.5f)*NAV_CELL_MM-cx)<62&&fabsf((y+.5f)*NAV_CELL_MM-cy)<62)Nav_SetDynamic((uint8_t)x,(uint8_t)y,1);
}
static void CheckCurve(void){
 uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);assert(c>2);
 for(unsigned i=1;i<c;++i)assert(Nav_SegmentClear(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 float r=PathFollow_MinRadius();assert(r==0||r>=59.9f);
 assert(fabsf(q[c-1].y_mm-NAV_GOAL_Y_MM)<.01f&&q[c-1].x_mm>=NAV_EXIT_OPEN_X0_MM);
}
/* Does every curved part keep the extra 10 mm from the printed map? */
static int WideClearance(void){
 uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);
 for(unsigned i=1;i<c;++i)
  if((fabsf(q[i].curvature)>1e-6f||fabsf(q[i-1].curvature)>1e-6f)&&
     !Nav_SegmentClearFixed(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,PATH_DETOUR_TURN_CLEARANCE_MM))return 0;
 return 1;
}
int main(void){
 /* The finish corridor between the tape (x 1200) and the box at (1450,150) is open on the printed map. */
 Nav_Init();
 assert(Nav_SegmentClear(1312.5f,612.5f,1312.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClear(1262.5f,612.5f,1262.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 assert(!Nav_SegmentClear(1337.5f,612.5f,1337.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 {const float x0=1200,x1=1500,y0=100,y1=375,lane=1312.5f;assert(lane>x0&&lane<x1&&y0<612&&y1>y0);}
 unsigned built=0,wide=0,lane_built=0,lane_wide=0,tried=0,lane_tried=0,planned=0;float tightest=1e9f;
 const float xs[]={900,1000,1100,1150,1250,1300,1350,1450,1550,1650};
 const float ys[]={520,600,680,760,840,920};
 for(unsigned ix=0;ix<sizeof xs/sizeof xs[0];++ix)for(unsigned iy=0;iy<sizeof ys/sizeof ys[0];++iy){
  Nav_Init();Block(xs[ix],ys[iy]);
  /* the car, 160 mm before the block along the original route direction */
  NavCell from={(uint8_t)((xs[ix]-200)/NAV_CELL_MM),(uint8_t)((ys[iy]+60)/NAV_CELL_MM)};
  if(Nav_IsBlocked(from.x,from.y))continue;
  NavXY start={(from.x+.5f)*NAV_CELL_MM,(from.y+.5f)*NAV_CELL_MM};
  uint16_t n=0;
  if(Nav_PlanToExit(from,path,NAV_CELLS>1024?1024:NAV_CELLS,&n)!=NAV_OK)continue;
  ++planned;++tried;
  NavCell exit=path[n-1];NavXY finish={(exit.x+.5f)*NAV_CELL_MM,NAV_GOAL_Y_MM};
  if(n==1){path[1]=path[0];n=2;}
  if(PathFollow_BuildRejoin(path,n,start,finish,NAV_ROUTE_GUIDES)>=2){
   ++built;CheckCurve();if(WideClearance())++wide;
   float r=PathFollow_MinRadius();if(r>0)tightest=fminf(tightest,r);
  }
  /* inner lane, as nav_run.c plans it */
  NavCell lane={NAV_LANE_CELL_X,NAV_LANE_CELL_Y};
  float lx=(lane.x+.5f)*NAV_CELL_MM,ly=(lane.y+.5f)*NAV_CELL_MM;
  if(start.y_mm>ly&&!Nav_IsBlocked(lane.x,lane.y)&&Nav_SegmentClear(lx,ly,lx,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM)){
   uint16_t m=0;++lane_tried;
   if(Nav_Plan(from,lane,path,NAV_CELLS>1024?1024:NAV_CELLS,&m)==NAV_OK){
    if(m==1){path[1]=path[0];m=2;}
    if(PathFollow_BuildLane(path,m,start,(NavXY){lx,ly})>=2){
     ++lane_built;CheckCurve();if(WideClearance())++lane_wide;
     uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);
     assert(fabsf(q[c-1].x_mm-lx)<.5f); /* the lane ends where it was asked to */
    }
   }
  }
 }
 printf("blocks planned %u: rejoin curves %u (wide turn clearance %u), lane curves %u of %u (wide %u), tightest radius %.1f mm\n",
        planned,built,wide,lane_built,lane_tried,lane_wide,tightest);
 assert(planned>20&&built>10&&lane_built>5);
 assert(tightest>=59.9f);
 puts("PASS: detour curves keep clearance, radius and the finish line; lane physically open.");
 return 0;
}
