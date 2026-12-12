/* O mode gives up on sensor obstacles instead of waiting forever. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
static void Blocked(float x,float y){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 nav_run.pose=(FollowPose){x,y,.6f};
 hits[0]=(RangeObstacle){1200,670,50};hits[1]=(RangeObstacle){1400,1000,80};
 hit_count=2;block_locked=outer_finish_required=1;StampHit(hits[0]);StampHit(hits[1]);
 backs=OBSTACLE_BACK_LIMIT;forgets=OBSTACLE_FORGET_LIMIT;tight=1;
 nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;
}
static unsigned Run(void){
 unsigned i;
 for(i=0;i<2000&&nav_run.phase!=NAV_RUN_TRACKING&&nav_run.phase!=NAV_RUN_FAULT;++i){
  if(backing)BackDone();
  if(replan_waiting)tick=replan_retry_at;
  NavRun_Task();
 }
 return i;
}
int main(void){
 /* Outside the outer-route window, as in the log: used to wait forever. */
 Blocked(694,897);unsigned n=Run();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK&&n<100);
 /* Walled in by recorded surfaces: dropped, then the route is planned. */
 Blocked(970,820);
 for(int dy=-120;dy<=120;dy+=40){RangeObstacle h={1070,820.0f+dy,60};StampHit(h);}
 Run();assert(nav_run.phase==NAV_RUN_TRACKING&&stuck_retries<=NAV_RUN_STUCK_IGNORE);
 /* Deep inside a fixed block's clearance: leaves in any direction in the end. */
 Blocked(850,890);Run();
 assert(nav_run.phase==NAV_RUN_TRACKING&&stuck_retries>=NAV_RUN_STUCK_IGNORE&&muted==0x0F);
 /* STOP still wins. */
 Blocked(970,820);NavRun_Enable(0);tick+=2000;NavRun_Task();assert(!left&&!right&&nav_run.phase!=NAV_RUN_TRACKING);
 NavRun_Prepare();assert(!stuck_retries&&!muted);
 puts("PASS: stuck recovery drops sensor obstacles and finds a route; STOP and reset still apply.");
 return 0;
}
