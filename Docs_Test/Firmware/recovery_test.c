/* recovery when the route is blocked, O mode. */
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
 const uint32_t g[6]={80000,200000,0,80000,200000,0};NavRun_Configure(g,400);
 mpu_test.gz_dps=0;for(int i=0;i<3;++i)Step();Calibrate();lm=rm=0;
}
static void Advance(void){
 lm+=nav_run.left_target*.02f;rm+=nav_run.right_target*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(nav_run.right_target-nav_run.left_target)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
static void To(float x){while(nav_run.pose.x_mm<x){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}}
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
static void Place(float x,float y,float deg){nav_run.pose=(FollowPose){x,y,deg*ROBOT_PI/180};}
/* J5 at 30 mm from a pose inside the clearance: the planner finds the start unsafe. */
static void Cornered(void){
 Start();To(1150);Place(1197,706,-24);Shot(1,30);assert(nav_run.phase==NAV_RUN_SCANNING);
 Settle();Shot(1,30);Shot(1,30);assert(nav_run.phase==NAV_RUN_REPLANNING);
}
/* Re-applied before every planning step: recovery rebuilds the measured layer. */
/* A measured cell that stays just inside the 78 mm planning clearance but outside the 57 mm reverse clearance. */
static void SealAhead(void){
 float px=nav_run.pose.x_mm,py=nav_run.pose.y_mm,c=cosf(nav_run.pose.yaw_rad),s=sinf(nav_run.pose.yaw_rad);
 int cx=(int)((px+75*c)/25),cy=(int)((py+75*s)/25);
 for(int dy=-4;dy<=4;++dy)for(int dx=-4;dx<=4;++dx){
  float x0=(cx+dx)*25.0f,y0=(cy+dy)*25.0f;
  float ex=fmaxf(fmaxf(x0-px,0),px-(x0+25)),ey=fmaxf(fmaxf(y0-py,0),py-(y0+25)),d=hypotf(ex,ey);
  float ahead=((x0+12.5f)-px)*c+((y0+12.5f)-py)*s;
  if(d>=62&&d<=74&&ahead>0){Nav_SetDynamic((uint8_t)(cx+dx),(uint8_t)(cy+dy),1);return;}
 }
}
static void SealBehind(void){for(unsigned y=24;y<=34;++y)for(unsigned x=49;x<=56;++x)Nav_SetDynamic(x,y,1);}
int main(void){
 /* 1. Reverse is bounded, straight back, then the car stands still before planning. */
 Cornered();
 {
  FollowPose from=nav_run.pose;unsigned reversing=0,settled=0,planning_before_still=0;float far=0;
  for(int i=0;i<600&&nav_run.phase!=NAV_RUN_TRACKING&&nav_run.phase!=NAV_RUN_FAULT;++i){
   Advance();
   if(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0&&nav_run.right_target<0)++reversing;
   if(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right&&reversing)++settled;
   if(nav_run.phase==NAV_RUN_REPLANNING&&!settled&&reversing)++planning_before_still;
   far=fmaxf(far,hypotf(nav_run.pose.x_mm-from.x_mm,nav_run.pose.y_mm-from.y_mm));
  }
  assert(reversing>3&&settled>=1&&!planning_before_still);
  assert(far<=OBSTACLE_BACK_MM+10);
  assert(nav_run.phase==NAV_RUN_TRACKING||nav_run.phase==NAV_RUN_FAULT);
  printf("reverse %u steps, still %u steps, farthest %.0f mm, end phase %d stage %u\n",reversing,settled,far,nav_run.phase,nav_run.avoid_stage);
 }
 /* 2. STOP while reversing: motors off at once, nothing resumes. */
 Cornered();
 for(int i=0;i<100&&!(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0);++i)Advance();
 assert(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0&&nav_run.right_target<0);
 NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 for(int i=0;i<30;++i)Step();assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16)&&nav_run.phase==NAV_RUN_SCANNING); /* STBY low, no step resumes */
 /* 3. Lease expiry while reversing: watchdog drops STBY, the run faults. */
 Cornered();
 for(int i=0;i<100&&!(nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0);++i)Advance();
 assert(nav_run.left_target<0);
 tick+=150;NavRun_WatchdogTick();assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 NavRun_Task();assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_LOOP_TIMEOUT&&!left&&!right);
 /* 4. Retreat blocked by a measured cell behind the car. */
 Cornered();
 {
  unsigned reversed=0;
  for(int i=0;i<600&&nav_run.phase!=NAV_RUN_FAULT&&nav_run.phase!=NAV_RUN_TRACKING;++i){
   if(nav_run.phase==NAV_RUN_REPLANNING)SealBehind();
   Advance();if(nav_run.left_target<0&&nav_run.right_target<0)++reversed;
  }
  assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_MAP_ERROR&&!left&&!right);
  assert(nav_run.avoid_stage==NAV_AVOID_RETREAT_BLOCKED&&!reversed);
 }
 /* 5. Every pose unsafe (a patch follows the car). */
 Start();To(1150);Place(1197,706,-24);Shot(1,59);Settle();Shot(1,59);Shot(1,59);assert(nav_run.phase==NAV_RUN_REPLANNING);
 {
  unsigned starts=0,was=0;
  for(int i=0;i<4000&&nav_run.phase!=NAV_RUN_FAULT&&nav_run.phase!=NAV_RUN_DONE;++i){
   if(nav_run.phase==NAV_RUN_REPLANNING)SealAhead();
   Advance();
   int now=nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target<0&&nav_run.right_target<0;if(now&&!was)++starts;was=now;
   if(nav_run.phase==NAV_RUN_TRACKING)Shot(1,500);
  }
  printf("no-path run: %u reverse starts, end phase %d stage %u\n",starts,nav_run.phase,nav_run.avoid_stage);
  assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_MAP_ERROR&&!left&&!right);
  assert(starts<=OBSTACLE_BACK_LIMIT);
  assert(starts>=1&&nav_run.avoid_stage==NAV_AVOID_RECOVERY_EXHAUSTED);
 }
 puts("PASS: reverse corridor validated, still before planning, STOP/lease win, limits kept, cause reported.");
 return 0;
}
