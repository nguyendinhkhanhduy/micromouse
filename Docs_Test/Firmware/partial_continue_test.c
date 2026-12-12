/* a route that only reaches a cell near the finish. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
static float lm,rm;
static void Submit(unsigned s,unsigned mm,int valid){
 NavRun_ShotStarted(s);vl53_test[s].valid=valid;vl53_test[s].range_status=valid?0:5;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
}
static void Start(void){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);Calibrate();lm=rm=0;
}
static void Advance(void){
 lm+=nav_run.left_target*.02f;rm+=nav_run.right_target*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(nav_run.right_target-nav_run.left_target)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
/* Confirm one obstruction on the route, as nav_obstacle_test does. */
static void Obstruct(void){
 while(nav_run.pose.x_mm<840){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}
 nav_run.pose=(FollowPose){1197,706,-24*ROBOT_PI/180};
 Submit(1,59,1);assert(nav_run.phase==NAV_RUN_SCANNING);
 mpu_test.gz_dps=0;for(unsigned i=0;i<10;++i)Step();
 Submit(1,59,1);Submit(1,59,1);assert(nav_run.phase==NAV_RUN_REPLANNING&&!left&&!right);
}
/* The recovery code rebuilds the dynamic layer from hits, so the seal is re-applied before each planning step. */
static void Seal(void){for(unsigned y=0;y<14;++y)for(unsigned x=44;x<NAV_COLS;++x)Nav_SetDynamic(x,y,1);}
int main(void){
 /* Whole finish region sealed: only a partial route exists, and no leg beyond its end. */
 Start();Obstruct();
 unsigned following=0,planned=0;
 for(unsigned i=0;i<3000&&nav_run.phase!=NAV_RUN_FAULT&&nav_run.phase!=NAV_RUN_DONE;++i){
  if(nav_run.phase==NAV_RUN_REPLANNING)Seal();
  Advance();
  if(nav_run.phase==NAV_RUN_TRACKING)Submit(1,500,1);
  if(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_PARTIAL&&(left||right))++following;
  if(nav_run.phase==NAV_RUN_REPLANNING)++planned;
 }
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_MAP_ERROR&&
        (nav_run.avoid_stage==NAV_AVOID_PARTIAL_END||nav_run.avoid_stage==NAV_AVOID_NO_PATH||
         nav_run.avoid_stage==NAV_AVOID_CURVE_REJECTED));
 assert(!left&&!right&&following>10&&planned>1);
 assert(nav_run.pose.y_mm>NAV_GOAL_Y_MM+100); /* never reported as finished */
 Step();assert(nav_run.phase==NAV_RUN_FAULT&&!left&&!right);
 /* A fresh run starts with a clean record: the same scenario behaves the same. */
 Start();Obstruct();assert(nav_run.error==NAV_RUN_OK);
 /* STOP while planning the next leg: nothing resumes. */
 for(unsigned i=0;i<3000&&nav_run.phase!=NAV_RUN_FAULT;++i){
  if(nav_run.phase==NAV_RUN_REPLANNING)Seal();
  Advance();if(nav_run.phase==NAV_RUN_TRACKING)Submit(1,500,1);
  if(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.replans>=1){NavRun_Enable(0);break;}
 }
 assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));for(unsigned i=0;i<20;++i)Step();assert(!left&&!right);
 puts("PASS: partial route end plans on, repeated end stops, cancel and new run clean.");
 return 0;
}
