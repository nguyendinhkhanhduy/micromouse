/* Replay the recorded obstacle and planning pose, with real planner/control. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
int main(void){
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();
 nav_run.pose=(FollowPose){1063,773,-.4f};
 hits[0]=(RangeObstacle){1274,717,50};hit_count=1;block_locked=1;
 StampHit(hits[0]);
 nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;NavRun_Enable(1);
 for(unsigned i=0;i<1000&&nav_run.phase==NAV_RUN_REPLANNING;++i)Replan();
 printf("phase %u stage %u endpoint %ld %ld replans %u\n",nav_run.phase,nav_run.avoid_stage,(long)nav_run.rejoin_x_mm,(long)nav_run.rejoin_y_mm,nav_run.replans);
 /* removing the upper-box padding restores a complete exit route. */
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_TO_GOAL);
 assert(nav_run.rejoin_y_mm==NAV_GOAL_Y_MM);
 NavRun_Enable(0);
 /* Seal the upper passage explicitly to retain the no-return regression. */
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();
 nav_run.pose=(FollowPose){1063,773,-.4f};
 hits[0]=(RangeObstacle){1274,717,50};hit_count=1;block_locked=1;StampHit(hits[0]);
 hits[1]=(RangeObstacle){1400,1000,80};hit_count=2;StampHit(hits[1]);
 for(unsigned y=42;y<NAV_ROWS;++y)for(unsigned x=42;x<=49;++x)Nav_SetDynamic(x,y,1);
 nav_run.phase=NAV_RUN_REPLANNING;replan_begin=2;NavRun_Enable(1);
 for(unsigned i=0;i<1000&&nav_run.phase==NAV_RUN_REPLANNING;++i)Replan();
 assert(!(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_PARTIAL&&nav_run.rejoin_x_mm<1003));
 /* Forget() keeps only the newest block, so the lower manual route is open again and taken to the finish instead of waiting. */
 assert(nav_run.phase!=NAV_RUN_TRACKING||nav_run.rejoin_y_mm==NAV_GOAL_Y_MM);
 NavRun_Enable(0);NavRun_Task();assert(!left&&!right);
 /* A short forward partial leg is still usable. */
 Setup();NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();
 nav_run.pose=(FollowPose){1587.5f,612.5f,-1.5707963268f};
 nav_run_path[0]=(NavCell){63,24};nav_run_path[1]=(NavCell){63,19};
 replan_cells=2;replan_begin=0;replan_s=INFINITY;
 endpoint_selected=END_NEAREST;endpoint_at_goal=0;reachable_end=(NavCell){63,19};
 nav_run.phase=NAV_RUN_REPLANNING;NavRun_Enable(1);Replan();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_PARTIAL);
 assert(nav_run.rejoin_x_mm==1588&&nav_run.rejoin_y_mm==488);
 NavRun_Enable(0);
 puts("PASS: recorded long return rejected; bounded recovery and forward partial routes remain available.");
 return 0;
}
