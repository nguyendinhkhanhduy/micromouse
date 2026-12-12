/* O mode may replan from a few mm inside the planning clearance. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
/* Block (85,100) spans y 950..1050: its lower face is at y=950. */
static void Begin(float gap,float yaw,uint8_t obstacle){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(obstacle);NavRun_Prepare();NavRun_Enable(1);
 nav_run.pose=(FollowPose){850,950-gap,yaw};
 backs=OBSTACLE_BACK_LIMIT;forgets=OBSTACLE_FORGET_LIMIT;tight=1;
 nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;
}
static void Plan(void){
 for(unsigned i=0;i<50&&nav_run.phase==NAV_RUN_REPLANNING&&!replan_waiting&&nav_run.error==NAV_RUN_OK;++i)Replan();
}
int main(void){
 /* 72 mm: inside 78, outside 68: a route starts beside the car. */
 Begin(72,0,1);
 NavXY q={nav_run.pose.x_mm,nav_run.pose.y_mm};
 assert(LeaveMargin(&q));
 assert(hypotf(q.x_mm-850,q.y_mm-878)<=NAV_RUN_START_EXIT_MAX_MM+.01f);
 assert(q.x_mm>=850-.01f); /* never behind the car */
 assert(Nav_SegmentClear(q.x_mm,q.y_mm,q.x_mm,q.y_mm,NAV_CLEARANCE_MM));
 Plan();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.plan_result==NAV_OK&&(nav_run.warning_flags&2));
 uint16_t n;const NavCurvePoint *c=PathFollow_Curve(&n);
 assert(n>2&&hypotf(c[0].x_mm-850,c[0].y_mm-878)<=NAV_RUN_START_EXIT_MAX_MM+.01f);
 for(unsigned i=1;i<n;++i)assert(Nav_SegmentClearFixed(c[i-1].x_mm,c[i-1].y_mm,c[i].x_mm,c[i].y_mm,NAV_CLEARANCE_MM-.5f)||c[i].y_mm<NAV_CLEARANCE_MM);
 /* 65 mm: closer than the body allows, still refused. */
 Begin(65,0,1);q=(NavXY){850,885};assert(!LeaveMargin(&q));
 Plan(); /* reversing is used up in Begin(), so the run reports that */
 assert(nav_run.phase!=NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_RECOVERY_EXHAUSTED&&!left&&!right);
 /* Facing the block: every safe point is behind the car, refused. */
 Begin(72,ROBOT_PI*.5f,1);q=(NavXY){850,878};assert(!LeaveMargin(&q));
 /* P keeps the full clearance. */
 Begin(72,0,0);Replan();
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_MAP_ERROR);
 puts("PASS: replanning from 68..78 mm moves ahead or beside; closer, backward-only and P are refused.");
 return 0;
}
