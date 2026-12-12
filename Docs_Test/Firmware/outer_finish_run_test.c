#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
static void Begin(float yaw){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 nav_run.phase=NAV_RUN_TRACKING;nav_run.pose=(FollowPose){970,820,yaw};
 /* inside the new route's start envelope (cruise 30 in this harness). */
 follower.speed_mm_s=20;follower.omega=.1f;follower.aligning=0;
 left=right=10;driving=1;
}
int main(void){
 Begin(.6f);AcceptMovingHit(2,(RangeObstacle){1200,670,50});
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_TO_GOAL);
 assert(outer_finish_required&&left==10&&right==10&&!follower.aligning);
 assert(follower.speed_mm_s==20&&nav_run.rejoin_x_mm==1585);
 tick+=150;NavRun_WatchdogTick();NavRun_Task();
 assert(nav_run.phase==NAV_RUN_FAULT&&!left&&!right);
 Begin(-1.2f);AcceptMovingHit(2,(RangeObstacle){1200,670,50});
 /* wrong heading stops, settles and plans again from the real pose. */
 assert(outer_finish_required&&!left&&!right&&nav_run.phase==NAV_RUN_SCANNING&&backing==2);
 NavRun_Enable(0);
 Begin(.6f);Stop();
 hits[0]=(RangeObstacle){1200,670,50};hits[1]=(RangeObstacle){1400,1000,80};
 hit_count=2;block_locked=1;StampHit(hits[0]);StampHit(hits[1]);
 nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;Replan();
 assert(outer_finish_required&&nav_run.phase!=NAV_RUN_TRACKING&&nav_run.replans==0);
 assert(!left&&!right);
 /* Leaving the trigger rectangle during recovery cannot restore the inner route. */
 nav_run.pose=(FollowPose){790,820,.6f};nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;Replan();
 assert(nav_run.phase!=NAV_RUN_TRACKING&&nav_run.replans==0&&!left&&!right);
 NavRun_Enable(0);NavRun_Prepare();assert(!outer_finish_required);
 puts("PASS: moving outer route, alignment stop, watchdog, blocked route and policy reset.");
 return 0;
}
