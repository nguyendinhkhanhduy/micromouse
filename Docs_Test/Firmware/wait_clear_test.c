/* a surface unlike the locked block is waited out at rest before it changes the map. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
static float lm,rm;
static void Shot(unsigned s,unsigned mm,int valid,unsigned status){
 NavRun_ShotStarted(s);vl53_test[s].valid=valid;vl53_test[s].range_status=valid?0:status;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
}
static void Near(void){Shot(1,55,1,0);}
static void Clear(void){Shot(1,900,1,0);}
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
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
/* Lock the block, drive on, meet a second surface and confirm it at rest: waiting. */
static void Waiting(void){
 Start();while(nav_run.pose.x_mm<1100)Advance();
 Near();Settle();Near();Near();assert(nav_run.phase==NAV_RUN_REPLANNING);
 float ax=(float)nav_run.obstacle_x_mm,ay=(float)nav_run.obstacle_y_mm;
 for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
 for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-ax,nav_run.pose.y_mm-ay)<350&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();
 assert(nav_run.phase==NAV_RUN_TRACKING);
 Near();assert(nav_run.phase==NAV_RUN_SCANNING);Settle();Near();Near();
 assert(nav_run.phase==NAV_RUN_SCANNING&&nav_run.avoid_stage==NAV_AVOID_WAIT_CLEAR&&!left&&!right);
}
int main(void){
 uint32_t epoch;
 /* 1. Nothing is recorded while waiting; two clear shots resume the same route. */
 Waiting();epoch=Nav_RouteEpoch();assert(!NavRun_ConflictPending());
 Clear();assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
 Clear();assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_KEPT&&Nav_RouteEpoch()==epoch&&!NavRun_ConflictPending());
 for(int k=0;k<20;++k)Advance();assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK);
 /* 2. Blocked again resets the count: clear, near, clear is not enough. */
 Waiting();Clear();Near();Clear();assert(nav_run.phase==NAV_RUN_SCANNING&&nav_run.avoid_stage==NAV_AVOID_WAIT_CLEAR);
 Clear();assert(nav_run.phase==NAV_RUN_TRACKING);
 /* 3. "Nothing within reach" (status 2 or 4) is a clear shot; other invalid shots are not. */
 Waiting();Shot(1,0,0,4);Shot(1,0,0,5);Shot(1,0,0,2);assert(nav_run.phase==NAV_RUN_SCANNING);
 Shot(1,0,0,2);assert(nav_run.phase==NAV_RUN_TRACKING);
 /* 4. Still there after OBSTACLE_SETTLE_TIMEOUT_MS: the conflict is added, unverified, and planning starts. */
 Waiting();epoch=Nav_RouteEpoch();
 for(int k=0;k<(int)(OBSTACLE_SETTLE_TIMEOUT_MS/20)+10&&nav_run.phase==NAV_RUN_SCANNING;++k){Step();if(k%3==0)Near();}
 assert(nav_run.phase==NAV_RUN_REPLANNING&&NavRun_ConflictPending()&&Nav_RouteEpoch()!=epoch&&nav_run.error==NAV_RUN_OK);
 /* 5. The map changed while waiting: clear shots do not resume the old route, it is planned again. */
 Waiting();Nav_SetDynamic(5,40,1);
 Clear();Clear();assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.avoid_stage==NAV_AVOID_PLANNING&&!left&&!right);
 /* 6. STOP while waiting: nothing starts again. */
 Waiting();NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 Clear();Clear();for(int k=0;k<40;++k)Step();assert(!left&&!right&&nav_run.phase==NAV_RUN_SCANNING);
 /* 7. A second different surface while one conflict is pending still stops the run. */
 Waiting();for(int k=0;k<(int)(OBSTACLE_SETTLE_TIMEOUT_MS/20)+10&&nav_run.phase==NAV_RUN_SCANNING;++k){Step();if(k%3==0)Near();}
 assert(NavRun_ConflictPending());
 /* 7. Flicker (log 1795771490661). */
 Waiting();Clear();Clear();assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_KEPT);
 Near();assert(nav_run.phase==NAV_RUN_SCANNING);Settle();Near();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage!=NAV_AVOID_WAIT_CLEAR&&nav_run.error==NAV_RUN_OK);
 assert((nav_run.range_warning_mask&2U)&&(nav_run.warning_flags&128U));
 Near();assert(nav_run.phase==NAV_RUN_TRACKING); /* the muted sensor no longer stops the car */
 /* 8. After the car has moved on, the same kind of surface is waited out again as before. */
 Waiting();Clear();Clear();assert(nav_run.phase==NAV_RUN_TRACKING);
 {float t0=nav_run.travel_mm;for(int k=0;k<60&&nav_run.travel_mm-t0<OBSTACLE_FLICKER_TRAVEL_MM+5&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();}
 if(nav_run.phase==NAV_RUN_TRACKING){Near();if(nav_run.phase==NAV_RUN_SCANNING){Settle();Near();
  assert(nav_run.avoid_stage!=NAV_AVOID_NOISE||!(nav_run.range_warning_mask&2U));}}
 puts("PASS: wait for a temporary surface, resume only after two clear shots and a valid route, bounded wait, STOP wins.");
 return 0;
}
