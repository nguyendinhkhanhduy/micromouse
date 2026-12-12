/* a new route is taken over while rolling only inside its speed envelope. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "../../../App/Control/nav_run.c"
#include <stdio.h>
static void Begin(float speed,float yaw){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 mpu_test.gz_dps=0;for(int i=0;i<3;++i)Step();Calibrate();
 PathFollow_SetGapCruise(600); /* a cruise speed set on the dashboard */
 nav_run.phase=NAV_RUN_TRACKING;nav_run.pose=(FollowPose){980,830,yaw};
 follower.speed_mm_s=speed;follower.omega=0;follower.aligning=0;left=right=10;driving=1;
}
int main(void){
 const float entry=atan2f(700-830,1160-980);
 /* Slow, already heading for the lower passage: keeps rolling. */
 Begin(120,entry);AcceptMovingHit(2,(RangeObstacle){1150,1000,10});
 uint16_t n;PathFollow_Curve(&n);
 printf("start envelope %.0f mm/s\n",Nav_CurveSpeeds()[0]*.1f);
 assert(nav_run.phase==NAV_RUN_TRACKING&&!follower.aligning&&follower.speed_mm_s==120);
 /* Faster than the new route allows at its start: stop, settle, then plan. */
 Begin(Nav_CurveSpeeds()[0]*.1f+200,entry);AcceptMovingHit(2,(RangeObstacle){1150,1000,10});
 assert(nav_run.phase==NAV_RUN_SCANNING&&backing==2&&!left&&!right);
 /* The coast moves the pose before planning starts. */
 float x0=nav_run.pose.x_mm;
 for(int i=0;i<30&&nav_run.phase==NAV_RUN_SCANNING;++i){
  htim3.cnt+= i<5?40:0;htim4.cnt+= i<5?(uint16_t)-40:0; /* both wheels forward for 5 steps */
  Step();
 }
 assert(nav_run.phase==NAV_RUN_REPLANNING);
 assert(fabsf(nav_run.pose.x_mm-x0)>1);
 for(int i=0;i<200&&nav_run.phase==NAV_RUN_REPLANNING;++i)NavRun_Task();
 assert(nav_run.phase==NAV_RUN_TRACKING&&follower.aligning);
 /* Wrong heading: stop as well. */
 Begin(120,.6f);AcceptMovingHit(2,(RangeObstacle){1150,1000,10});
 assert(nav_run.phase==NAV_RUN_SCANNING&&backing==2&&!left&&!right);
 /* STOP during the settle wins. */
 NavRun_Enable(0);Step();assert(!left&&!right&&nav_run.phase!=NAV_RUN_TRACKING);
 puts("PASS: rolling hand-over inside the envelope; late sightings stop, settle and plan from the real pose.");
 return 0;
}
