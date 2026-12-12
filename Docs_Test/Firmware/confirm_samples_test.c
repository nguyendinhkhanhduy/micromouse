/* Confirmation takes one agreeing echo at rest. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
static float lm,rm;
static void Shot(unsigned s,unsigned mm,int valid){
 NavRun_ShotStarted(s);vl53_test[s].valid=valid;vl53_test[s].range_status=valid?0:5;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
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
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
static void Sighting(void){Start();while(nav_run.pose.x_mm<1100)Advance();Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);Settle();}
int main(void){
 /* One echo at rest that agrees with the sighting made while driving confirms. */
 Sighting();assert(nav_run.confidence_samples==0);
 uint32_t epoch=Nav_RouteEpoch();
 Shot(1,55,1);assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.confidence_samples==1&&Nav_RouteEpoch()!=epoch);
 /* An echo that disagrees by more than OBSTACLE_CONFIRM_MM does not confirm; the same value twice does. */
 Sighting();{uint32_t e=Nav_RouteEpoch();Shot(1,55-OBSTACLE_CONFIRM_MM-5,1);
  assert(nav_run.phase!=NAV_RUN_REPLANNING&&Nav_RouteEpoch()==e&&!left&&!right);
  Shot(1,55-OBSTACLE_CONFIRM_MM-5,1);assert(nav_run.phase==NAV_RUN_REPLANNING&&Nav_RouteEpoch()!=e);}
 /* An invalid echo changes nothing; the next valid one confirms. */
 Sighting();{uint32_t e=Nav_RouteEpoch();Shot(1,0,0);assert(nav_run.phase==NAV_RUN_SCANNING&&Nav_RouteEpoch()==e);
  Shot(1,55,1);assert(nav_run.phase==NAV_RUN_REPLANNING&&Nav_RouteEpoch()!=e);}
 /* Noise: clear shots at rest resume, nothing recorded. */
 Sighting();{uint32_t e=Nav_RouteEpoch();Shot(1,900,1);Shot(1,900,1);
  assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==e&&nav_run.confidence_samples==0);}
 puts("PASS: one agreeing echo at rest confirms; invalid or distant echoes retry; noise resumes.");
 return 0;
}
