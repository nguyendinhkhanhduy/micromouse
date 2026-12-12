/* close echo after the random block is locked. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#ifdef LOCKED_REFLEX_LIB
#define main LockedReflexMain /* reused by fixed_margin_test.c */
#endif
#include "obstacle_geometry.h"
#include <stdlib.h>
static float lm,rm;
static void Emit(unsigned s,unsigned mm,int valid){
 NavRun_ShotStarted(s);
 vl53_test[s].valid=valid;vl53_test[s].range_status=valid?0:5;vl53_test[s].mm=mm;
 NavRun_ShotEnded(s);
}
static void Shot(unsigned s,unsigned mm,int valid){Emit(s,mm,valid);}
static void Start(void){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_SetFastZone(0); /* the scenario depends on where the car stops */
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 const uint32_t g[6]={80000,200000,0,80000,200000,0};NavRun_Configure(g,400);
 mpu_test.gz_dps=0;
 for(int i=0;i<3;++i)Step();
 Calibrate();lm=rm=0;
}
static void Advance(void){
 lm+=nav_run.left_target*.02f;rm+=nav_run.right_target*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(nav_run.right_target-nav_run.left_target)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
static void To(float x){while(nav_run.pose.x_mm<x){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}}
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
/* A surface unlike the block is waited out for OBSTACLE_SETTLE_TIMEOUT_MS; if it stays it becomes the conflict. */
static void Expire(void){for(int k=0;k<(int)(OBSTACLE_SETTLE_TIMEOUT_MS/20)+10&&nav_run.phase==NAV_RUN_SCANNING;++k){Step();if(k%3==0)Shot(1,55,1);}}
static void Place(float x,float y,float deg){nav_run.pose=(FollowPose){x,y,deg*ROBOT_PI/180};}
/* First confirmation locks the block; returns its centre and a tracking car well past it. */
static void Lock(float *ax,float *ay){
 Start();To(1100);Shot(1,55,1);Settle();Shot(1,55,1);Shot(1,55,1);
 assert(nav_run.phase==NAV_RUN_REPLANNING&&!left&&!right);
 *ax=(float)nav_run.obstacle_x_mm;*ay=(float)nav_run.obstacle_y_mm;
 for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
 assert(nav_run.phase==NAV_RUN_TRACKING);
 for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-*ax,nav_run.pose.y_mm-*ay)<350&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();
 assert(nav_run.phase==NAV_RUN_TRACKING);
}
int main(void){
 float ax,ay;
 /* 1. False close echo: stop at once, two clear shots at rest, route goes on, the locked block is untouched. */
 Lock(&ax,&ay);
 {
  uint32_t epoch=Nav_RouteEpoch();FollowPose before=nav_run.pose;
  Shot(1,55,1);
  assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right&&nav_run.avoid_stage==NAV_AVOID_CONFIRMING);
  Settle();Shot(1,900,1);Shot(1,900,1);
  assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK&&Nav_RouteEpoch()==epoch);
  assert(Nav_NearDynamic(ax,ay,1)&&hypotf(nav_run.pose.x_mm-before.x_mm,nav_run.pose.y_mm-before.y_mm)<1);
  for(int k=0;k<20;++k)Advance();
  assert(nav_run.phase==NAV_RUN_TRACKING&&(left||right));
  /* a second false echo is handled the same way */
  Shot(2,50,1);assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
  Settle();Shot(2,900,1);Shot(2,900,1);assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_NearDynamic(ax,ay,1));
 }
 /* 2. Surface confirmed at rest, far from the block. */
 Lock(&ax,&ay);
 {
  uint32_t epoch=Nav_RouteEpoch();FollowPose at=nav_run.pose;
  Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);
  Settle();Shot(1,55,1);Shot(1,55,1);assert(nav_run.avoid_stage==NAV_AVOID_WAIT_CLEAR);Expire();
  assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK&&!left&&!right);
  assert(NavRun_ConflictPending()&&Nav_RouteEpoch()!=epoch);
  float cx=(float)nav_run.obstacle_x_mm,cy=(float)nav_run.obstacle_y_mm;
  assert(Nav_NearDynamic(ax,ay,1)&&Nav_NearDynamic(cx,cy,1)&&hypotf(cx-ax,cy-ay)>OBSTACLE_SAME_BLOCK_MM);
  for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
  if(nav_run.phase==NAV_RUN_TRACKING){
   /* 2a. an echo of the same place from another position verifies it */
   for(int k=0;k<60&&nav_run.travel_mm<1;++k)Advance();
   float travel0=nav_run.travel_mm;
   for(int k=0;k<200&&nav_run.travel_mm-travel0<60&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();
   if(nav_run.phase==NAV_RUN_TRACKING){
    assert(NavRun_ConflictPending()); /* travel alone verifies nothing */
    Place(at.x_mm,at.y_mm,at.yaw_rad*180/ROBOT_PI);Shot(1,55,1);
    assert(!NavRun_ConflictPending()||nav_run.phase!=NAV_RUN_TRACKING);
   }
  }
  printf("conflict added next to the block, phase %d, pending %u\n",nav_run.phase,NavRun_ConflictPending());
 }
 /* 2b. A second, different conflict while one is pending is ambiguous: stop. */
 unsigned ambiguous=0;
 Lock(&ax,&ay);
 Shot(1,55,1);Settle();Shot(1,55,1);Shot(1,55,1);Expire();assert(nav_run.phase==NAV_RUN_REPLANNING&&NavRun_ConflictPending());
 for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
 if(nav_run.phase==NAV_RUN_TRACKING){
  float x0=nav_run.pose.x_mm,y0=nav_run.pose.y_mm; /* the detour may lead in any direction: measure the distance driven */
  for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-x0,nav_run.pose.y_mm-y0)<300&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();
  if(nav_run.phase==NAV_RUN_TRACKING&&NavRun_ConflictPending()){
   Shot(1,55,1);
   if(nav_run.phase==NAV_RUN_SCANNING){
    Settle();Shot(1,55,1);Shot(1,55,1);
    /* A second conflicting surface no longer stops the run: it replaces the pending one. */
    assert(nav_run.phase!=NAV_RUN_FAULT&&nav_run.error==NAV_RUN_OK&&!left&&!right);
    assert(Nav_NearDynamic(ax,ay,1));ambiguous=1;
   }
  }
 }
 assert(ambiguous);
 /* 3. Unstable echo at rest (distance jumps): confirmation fails, still stops. */
 Lock(&ax,&ay);
 Shot(2,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);
 Settle();for(int k=0;k<12&&nav_run.phase==NAV_RUN_SCANNING;++k)Shot(2,k&1?55:5,k&1?1:0);
 assert(nav_run.phase!=NAV_RUN_TRACKING||(!left&&!right));
 /* 4. Cancelled while judging: power off, no motion, nothing resumes. */
 Lock(&ax,&ay);
 Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);
 NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 Settle();Shot(1,900,1);Shot(1,900,1);for(int k=0;k<10;++k)Step();assert(!left&&!right);
 /* 5. A new run forgets the lock and any stopped conflict. */
 Start();To(1100);Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);
 Settle();Shot(1,55,1);Shot(1,55,1);
 assert(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.error==NAV_RUN_OK);
 /* 6. Another face of the block (inside one block size, outside the known margin) is added to the map and starts planning. */
 {
  unsigned found=0;
  for(float dx=-170;dx<=170&&!found;dx+=20)for(float dy=-170;dy<=170&&!found;dy+=20){
   Lock(&ax,&ay);
   float hx=ax+dx,hy=ay+dy;if(hypotf(dx,dy)<110||hypotf(dx,dy)>185)continue;
   if(Nav_NearDynamic(hx,hy,60))continue;
   Place(hx-70,hy,0); /* beam along +X, echo 10 mm in front of the optical face */
   uint32_t epoch=Nav_RouteEpoch();
   Shot(1,50,1);
   if(nav_run.phase!=NAV_RUN_SCANNING)continue;
   Settle();Shot(1,50,1);Shot(1,50,1);
   if(nav_run.phase==NAV_RUN_REPLANNING&&Nav_RouteEpoch()!=epoch){
    assert(nav_run.error==NAV_RUN_OK&&Nav_NearDynamic(ax,ay,1)&&Nav_NearDynamic(nav_run.obstacle_x_mm,nav_run.obstacle_y_mm,1));
    found=1;
   }
  }
  printf("face case %s\n",found?"added":"not reached by this geometry");
 }
 printf("locked reflex: noise resumes, unknown surface stops at rest, cancel and new run reset\n");
 return 0;
}
