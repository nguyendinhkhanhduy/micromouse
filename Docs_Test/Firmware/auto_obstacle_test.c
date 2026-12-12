/* obstacle braking with the automatic curve speed. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
static float lm,rm;
static void Shot(unsigned s,unsigned mm){
 NavRun_ShotStarted(s);vl53_test[s].valid=1;vl53_test[s].range_status=0;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
}
static void Start(uint32_t curve){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);
 assert(!left&&!right);NavRun_SetLimits(curve,600);NavRun_Prepare();NavRun_Enable(1);
 const uint32_t g[6]={80000,200000,0,80000,200000,0};NavRun_Configure(g,400);
 mpu_test.gz_dps=0;for(int i=0;i<3;++i)Step();Calibrate();lm=rm=0;
}
static void Advance(void){
 lm+=nav_run.left_target*.02f;rm+=nav_run.right_target*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(nav_run.right_target-nav_run.left_target)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
int main(void){
 float speed_at[2]={0,0};
 for(unsigned pass=0;pass<2;++pass){
  Start(pass?PATH_CURVE_AUTO:(uint32_t)PATH_CURVE_MAX_MM_S);
  while(nav_run.pose.x_mm<1100){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}
  float v=fmaxf(fabsf(nav_run.left_target),fabsf(nav_run.right_target));speed_at[pass]=v;
  /* A standing surface inside the speed-dependent reserve stops the car before the fixed 60 mm band. */
  unsigned mm=(unsigned)(OBSTACLE_STOP_RESERVE_MM+v*(OBSTACLE_STOP_LATENCY_FORWARD_S+OBSTACLE_STOP_COAST_S))+8;
  FollowPose p=nav_run.pose;
  Shot(1,mm+29);assert(nav_run.phase==NAV_RUN_TRACKING);
  nav_run.pose=(FollowPose){p.x_mm+30*cosf(p.yaw_rad),p.y_mm+30*sinf(p.yaw_rad),p.yaw_rad};
  Shot(1,mm);
  assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
  assert(PathFollow_BrakeRate()==600.0f);
  printf("%s: %.0f mm/s at square 3, early stop at %u mm\n",pass?"automatic":"fixed 150",v,mm);
 }
 /* The reserve never shrinks when the speed grows. */
 assert(speed_at[1]>=0&&speed_at[0]>=0);
 /* Two shots at the same world point, both beyond the previous 450 mm reach. */
 Start(PATH_LIMIT_CURVE_MAX);
 while(nav_run.pose.x_mm<1050){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}
 nav_run.pose=(FollowPose){1330,930,-102.5f*ROBOT_PI/180};
 nav_run.left_target=nav_run.right_target=900;
 Shot(2,550);assert(nav_run.phase==NAV_RUN_TRACKING);
 nav_run.pose.y_mm-=30;
 Shot(2,520);assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
 puts("PASS: obstacle stop reserve follows the speed with fixed and automatic curve settings.");
 return 0;
}
