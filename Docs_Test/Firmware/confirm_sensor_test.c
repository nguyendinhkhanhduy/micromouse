/* which sensor the scan loop should measure back to back. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
static float lm,rm;
static void Shot(unsigned s,unsigned mm){
 NavRun_ShotStarted(s);vl53_test[s].valid=1;vl53_test[s].range_status=0;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
}
static void Start(void){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 mpu_test.gz_dps=0;for(int i=0;i<3;++i)Step();Calibrate();lm=rm=0;
}
static void Advance(void){
 lm+=nav_run.left_target*.02f;rm+=nav_run.right_target*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(nav_run.right_target-nav_run.left_target)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
int main(void){
 Start();
 assert(NavRun_ConfirmationSensor()==-1); /* tracking: normal rotation */
 while(nav_run.pose.x_mm<1100)Advance();
 Shot(2,252);assert(nav_run.phase==NAV_RUN_TRACKING&&NavRun_ConfirmationSensor()==2);
 Shot(2,252);assert(nav_run.phase==NAV_RUN_TRACKING&&NavRun_ConfirmationSensor()==-1);
 Shot(2,55);assert(nav_run.phase==NAV_RUN_SCANNING);
 /* The car has just stopped: no shot until the wheels have been still. */
 assert(NavRun_ConfirmationSensor()==-1);
 for(int i=0;i<10;++i)Step();
 assert(NavRun_ConfirmationSensor()==2);
 /* A shot started during the settle is not accepted as a confirmation. */
 Shot(2,55);assert(nav_run.phase==NAV_RUN_REPLANNING&&NavRun_ConfirmationSensor()==-1);
 /* Backing up and a sensor that was muted never ask for back-to-back shots. */
 Start();while(nav_run.pose.x_mm<1150)Advance();
 nav_run.pose=(FollowPose){1197,706,-24*ROBOT_PI/180};
 Shot(1,30);for(int i=0;i<10;++i)Step();assert(NavRun_ConfirmationSensor()==1);Shot(1,30);Shot(1,30);
 for(int i=0;i<200&&!(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0);++i)Advance();
 assert(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0&&NavRun_ConfirmationSensor()==-1);
 NavRun_Enable(0);assert(NavRun_ConfirmationSensor()==-1);
 puts("PASS: confirmation sensor only at rest, never while backing or disabled.");
 return 0;
}
