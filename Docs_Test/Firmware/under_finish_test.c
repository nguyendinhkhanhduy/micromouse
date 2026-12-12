/* the manual route below (125,85) is preferred to the upper loop. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
#include <stdio.h>
static float FixedGap(void){
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);float g=1e9f;
 for(unsigned i=0;i<n;++i)for(unsigned k=0;k<17;++k){
  float ox=nav_fixed_obstacles[k].x_cm*10.0f,oy=nav_fixed_obstacles[k].y_cm*10.0f;
  g=fminf(g,hypotf(fmaxf(fmaxf(ox-50-q[i].x_mm,0),q[i].x_mm-ox-50),fmaxf(fmaxf(oy-50-q[i].y_mm,0),q[i].y_mm-oy-50)));
 }
 return g;
}
static float Top(void){uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);float t=0;for(unsigned i=0;i<n;++i)t=fmaxf(t,q[i].y_mm);return t;}
static void Begin(void){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 nav_run.phase=NAV_RUN_TRACKING;nav_run.pose=(FollowPose){980,830,.6f};
 follower.speed_mm_s=20;follower.aligning=0;left=right=10;driving=1;
}
int main(void){
 /* Screenshot pose, obstacle away from the lower passage: the lower route is used. */
 Begin();AcceptMovingHit(2,(RangeObstacle){1150,1000,10});
 /* Heading 0.6 rad against a south-east entry: stops and plans after settling. */
 assert(nav_run.phase==NAV_RUN_SCANNING&&backing==2&&!outer_finish_required&&!left&&!right);
 assert(Top()<=900);
 printf("lower route: highest y %.0f, nearest printed block %.1f mm\n",Top(),FixedGap());
 assert(FixedGap()>=NAV_CLEARANCE_MM-.5f);
 /* Obstacle in the lower passage: the lower route is refused, the upper loop remains. */
 Begin();AcceptMovingHit(2,(RangeObstacle){1250,700,10});
 assert(nav_run.phase!=NAV_RUN_FAULT&&outer_finish_required&&Top()>1000);
 /* Obstacle on the x=1300 lane: the straight drop is also blocked, other fallbacks run. */
 Begin();hits[0]=(RangeObstacle){1300,350,70};hit_count=1;StampHit(hits[0]);
 NavCell p[2];NavXY f;assert(!PathFollow_UnderFinish(p,(NavXY){980,830},hits,1,&f));
 puts("PASS: lower user route first, upper loop only when the passage is blocked.");
 return 0;
}
