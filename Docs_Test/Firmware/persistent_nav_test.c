#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
static void Blocked(void){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 nav_run.pose=(FollowPose){970,820,.6f};
 hits[0]=(RangeObstacle){1200,670,50};hits[1]=(RangeObstacle){1400,1000,80};
 hit_count=2;block_locked=outer_finish_required=1;StampHit(hits[0]);StampHit(hits[1]);
 backs=OBSTACLE_BACK_LIMIT;forgets=OBSTACLE_FORGET_LIMIT;tight=1;
 ReplanFailed(4,NAV_AVOID_CURVE_REJECTED);
 assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK&&replan_waiting);
 assert(!left&&!right);
}
int main(void){
 Blocked();uint32_t epoch=Nav_RouteEpoch();
 tick+=NAV_RUN_REPLAN_RETRY_MS-1;NavRun_Task();assert(Nav_RouteEpoch()==epoch);
 /* retries before NAV_RUN_STUCK_FORGET keep the recorded obstacles. */
 for(unsigned i=0;i+2<NAV_RUN_STUCK_FORGET;++i){
  tick=replan_retry_at;NavRun_Task();
  /* The outer-lane rule is dropped now, so the grid search runs for a few calls. */
  for(unsigned k=0;k<40&&!replan_waiting&&nav_run.phase==NAV_RUN_REPLANNING;++k)NavRun_Task();
  assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK);
  assert(replan_waiting&&!left&&!right&&backs==OBSTACLE_BACK_LIMIT);
 }
 hit_count=1;Nav_ClearDynamic();StampHit(hits[0]);
 tick=replan_retry_at;NavRun_Task();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_TO_GOAL);
 assert(nav_run.error==NAV_RUN_OK&&nav_run.rejoin_y_mm==NAV_GOAL_Y_MM);
 Nav_InvalidateRoute();Step();
 assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK&&replan_waiting);
 Blocked();nav_run.phase=NAV_RUN_TRACKING;follower.fault=0;follower.done=1;
 following_partial=1;partial_legs=OBSTACLE_PARTIAL_LEGS;Step();
 assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK&&replan_waiting);
 assert(nav_run.avoid_stage==NAV_AVOID_PARTIAL_END&&!left&&!right);
 Blocked();epoch=Nav_RouteEpoch();NavRun_Enable(0);tick+=2000;NavRun_Task();
 assert(!left&&!right&&Nav_RouteEpoch()==epoch);
 Blocked();driving=1;tick+=150;NavRun_WatchdogTick();NavRun_Task();
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_LOOP_TIMEOUT&&!left&&!right);
 Blocked();tick=0xfffffff0U;RetryNavigation(3,NAV_AVOID_NO_PATH);epoch=Nav_RouteEpoch();
 tick=20;NavRun_Task();assert(Nav_RouteEpoch()==epoch);
 tick=replan_retry_at;NavRun_Task();assert(nav_run.phase==NAV_RUN_REPLANNING);
 NavRun_Enable(0);NavRun_Prepare();assert(!replan_waiting);
 Setup();backs=OBSTACLE_BACK_LIMIT;hit_count=0;
 ReplanFailed(3,NAV_AVOID_NO_PATH);
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_MAP_ERROR);
 puts("PASS: persistent O retry, resume on valid route, stale-curve recovery, STOP, watchdog, rollover and P behavior.");
 return 0;
}
