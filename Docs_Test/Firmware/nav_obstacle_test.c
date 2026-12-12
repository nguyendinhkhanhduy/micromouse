#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
#include "range_obstacle.h"

static void Submit(unsigned sensor,unsigned mm,int valid){
 NavRun_ShotStarted(sensor);
 vl53_test[sensor].valid=valid;vl53_test[sensor].range_status=valid?0:5;
 vl53_test[sensor].mm=mm;
 NavRun_ShotEnded(sensor);
}
static void Start(void){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);Calibrate();
}
static void Advance(float *lm,float *rm){
 float vl=nav_run.left_target,vr=nav_run.right_target;
 *lm+=vl*.02f;*rm+=vr*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(*lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(*rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(vr-vl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
/* Distance from p to the whole current curve. */
static float CurveDistance(NavXY p){
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);float best=1e9f;
 for(unsigned i=0;i<n;++i)best=fminf(best,hypotf(q[i].x_mm-p.x_mm,q[i].y_mm-p.y_mm));
 return best;
}
/* Drive in square 3 until two side echoes of one surface, 17 mm apart along the way, can each lie between lo and hi mm from the curve. */
static unsigned PairMm;
static uint32_t pair_epoch;
static int DrivePair(float lo,float hi,unsigned min_mm,unsigned max_mm){
 const uint32_t g[6]={80000,200000,0,80000,200000,0};
 Start();NavRun_Configure(g,400);float lm=0,rm=0;
 for(unsigned i=0;i<20000&&nav_run.phase==NAV_RUN_TRACKING&&nav_run.pose.x_mm<1150;++i){
  Advance(&lm,&rm);
  if(nav_run.pose.x_mm<700||nav_run.left_speed+nav_run.right_speed<70)continue;
  FollowPose a=nav_run.pose,b=a;
  b.x_mm+=17*cosf(a.yaw_rad);b.y_mm+=17*sinf(a.yaw_rad);
  for(unsigned s=0;s<4;++s)for(unsigned mm=min_mm;mm<=max_mm;++mm){
   RangeObstacle h[2];int ok=1;
   for(unsigned k=0;k<2&&ok;++k){
    FollowPose p=k?b:a;NavXY axle={p.x_mm,p.y_mm};
    ok=RangeObstacle_Project((uint8_t)s,axle,p.yaw_rad,mm,mm,&h[k])&&
       Obstacle_HitInField(h[k].x_mm,h[k].y_mm,h[k].radius_mm)&&
       !Nav_NearFixed(h[k].x_mm,h[k].y_mm,60)&&!RangeObstacle_Known((uint8_t)s,axle,p.yaw_rad,(uint16_t)mm,60);
    float d=ok?CurveDistance((NavXY){h[k].x_mm,h[k].y_mm}):0;
    ok=ok&&d>lo&&d<hi;
   }
   if(!ok)continue;
   pair_epoch=Nav_RouteEpoch();
   Submit(s,mm,1);
   if(nav_run.phase==NAV_RUN_SCANNING){PairMm=mm;return (int)s;}
   assert(nav_run.phase==NAV_RUN_TRACKING&&(left||right));
   nav_run.pose.x_mm=b.x_mm;nav_run.pose.y_mm=b.y_mm;
   Submit(s,mm,1);PairMm=mm;return (int)s;
  }
 }
 return -1;
}
static void RouteCorridor(void){
 for(unsigned kind=0;kind<3;++kind){
  int s=DrivePair(30,115,30,59);assert(s>=0);
  assert(nav_run.phase==NAV_RUN_SCANNING&&nav_run.avoid_stage==NAV_AVOID_CONFIRMING&&!left&&!right);
  uint32_t epoch=Nav_RouteEpoch();
  mpu_test.gz_dps=0;
  Submit((unsigned)s,PairMm,1); /* emitted before the car settled: ignored */
  assert(nav_run.phase==NAV_RUN_SCANNING&&Nav_RouteEpoch()==epoch);
  for(unsigned i=0;i<10;++i){Step();assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);}
  if(kind==0){ /* nothing there: noise, carry on with the map unchanged */
   Submit((unsigned)s,500,1);assert(nav_run.phase==NAV_RUN_SCANNING);
   Submit((unsigned)s,500,1);
   assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_NOISE&&Nav_RouteEpoch()==epoch);
  }else if(kind==1){ /* the stationary echo triggers replanning directly */
   Submit((unsigned)s,PairMm,1);
   assert(nav_run.phase==NAV_RUN_REPLANNING&&Nav_RouteEpoch()!=epoch&&!left&&!right);
  }else{ /* STOP while confirming wins */
   NavRun_Enable(0);NavRun_ReportBegin();
   Submit((unsigned)s,PairMm,1);
   for(unsigned i=0;i<20;++i){Step();assert(!left&&!right);}
   assert(Nav_RouteEpoch()==epoch);
  }
 }
 /* Repeated side echoes leave both the map and the running route alone. */
 int s=DrivePair(145,160,60,220);assert(s>=0);
 for(unsigned i=0;i<10;++i)Submit((unsigned)s,PairMm,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==pair_epoch&&!nav_run.replans&&(left||right));
 puts("side echoes ignored, route obstruction confirmed at rest");
}
int main(void){
 /* run with only J4 online. Two lost forward ports cannot guide O. */
 Start();
 vl53_test[1].ready=vl53_test[2].ready=vl53_test[3].ready=0;
 Step();assert(nav_run.phase!=NAV_RUN_FAULT&&nav_run.error==NAV_RUN_OK); /* warning only */
 assert(nav_run.range_warning_mask==14&&!nav_run.replans);
 /* Even with matching gyro/encoder yaw, a powered wheel with no useful response must cut both outputs. */
 keep_start_heading=1;
 for(unsigned stuck=0;stuck<2;++stuck){
  Start();
  for(unsigned i=0;i<100&&nav_run.phase==NAV_RUN_TRACKING;++i){
   if(stuck==0)++htim4.cnt;else ++htim3.cnt;
   mpu_test.gz_dps=4.25f;Step();
  }
  /* one silent encoder warns and its wheel stays on feed-forward. */
  assert(nav_run.phase==NAV_RUN_TRACKING&&(nav_run.warning_flags&64)&&(left||right));
  assert(fabsf(nav_run.left_pwm_percent)<60&&fabsf(nav_run.right_pwm_percent)<60);
 }
 /* both silent no longer stops; it warns on capped feed-forward. */
 Start();
 for(unsigned i=0;i<400&&nav_run.phase==NAV_RUN_TRACKING;++i){mpu_test.gz_dps=0;Step();assert(i>=150||nav_run.phase==NAV_RUN_TRACKING);}
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK&&(nav_run.warning_flags&64));
 assert(fabsf(nav_run.left_pwm_percent)<=60&&fabsf(nav_run.right_pwm_percent)<=60);
 keep_start_heading=0;
 Start();
 nav_run.pose.y_mm-=12;
 Step();
 assert(nav_run.phase==NAV_RUN_TRACKING && (nav_run.warning_flags&3));
 htim3.cnt=(uint16_t)(htim3.cnt+2000);
 Step();
 assert(nav_run.phase==NAV_RUN_TRACKING && (nav_run.warning_flags&8)); /* O runs on */
 /* P runs on as well. */
 Start();NavRun_Enable(0);NavRun_SetObstacleMode(0);NavRun_Prepare();NavRun_Enable(1);Calibrate();
 htim3.cnt=(uint16_t)(htim3.cnt+2000);Step();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK&&(nav_run.warning_flags&9));
 Start();
 mpu_test.gz_dps=245;Step();
 assert(nav_run.phase==NAV_RUN_TRACKING && nav_run.imu_reason==0);
 mpu_test.gz_dps=970;Step();
 assert(nav_run.phase==NAV_RUN_TRACKING && (nav_run.warning_flags&32));
 keep_start_heading=1;Start();
 const uint32_t gains[6]={200000,200000,0,200000,200000,0};
 NavRun_Configure(gains,700);
 for(unsigned i=0;i<12;++i)Step();
 assert(nav_run.phase==NAV_RUN_TRACKING && NavRun_WantsScan()); /* from the start line */
 assert(fmaxf(fabsf(nav_run.left_target),fabsf(nav_run.right_target))>50);
 /* Log: the right encoder only jitters while the wheel turns. */
 Start();NavRun_Configure(gains,400);
 {
  float a=0,b=0;unsigned i=0;
  for(;i<600&&nav_run.phase==NAV_RUN_TRACKING;++i){
   float vl=nav_run.left_target;a+=vl*.02f;
   htim3.cnt=(uint16_t)(int32_t)lroundf(a*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
   htim4.cnt=(uint16_t)(i&1);mpu_test.gz_dps=0;Step();(void)b;
  }
  assert(nav_run.warning_flags&64);
  assert(nav_run.phase==NAV_RUN_TRACKING&&fabsf(nav_run.right_pwm_percent)<=60);
  puts("dead right encoder: warned, runs on");
 }
 /* Sustained yaw disagreement can also occur before either wheel translates. */
 Start();mpu_test.gz_dps=150;
 for(unsigned i=0;i<30&&nav_run.phase==NAV_RUN_TRACKING;++i)Step();
 assert(nav_run.phase==NAV_RUN_TRACKING&&(nav_run.warning_flags&8)&&nav_run.encoder_reason==6);
 /* On a clear course, entering the scan zone uses the normal path profile. */
 keep_start_heading=0;Start();NavRun_Configure(gains,700);
 {
  float a=0,b=0,zone_peak=0;
  for(unsigned i=0;i<20000&&nav_run.phase==NAV_RUN_TRACKING&&nav_run.pose.x_mm<1190;++i){
   Advance(&a,&b);
   float target=(nav_run.left_target+nav_run.right_target)*.5f;
   assert(target>=0 && target<=700.1f);
   if(nav_run.pose.x_mm>=600)zone_peak=fmaxf(zone_peak,target);
  }
  assert(nav_run.phase==NAV_RUN_TRACKING&&zone_peak>200);
  printf("Clear scan zone, 700 mm/s request: peak reference %.1f mm/s\n",zone_peak);
 }
 keep_start_heading=0;
 Start();float lm=0,rm=0;unsigned samples=0,moving=0;
 assert(NavRun_WantsScan());
 for(unsigned i=0;i<80000&&nav_run.phase!=NAV_RUN_DONE;++i){
  assert(nav_run.phase==NAV_RUN_TRACKING && nav_run.error==NAV_RUN_OK);
  Advance(&lm,&rm);
  if(NavRun_WantsScan()&&i%3==0){
   unsigned j=samples++%4;float l=left,r=right;
   Submit(j,500,(samples%7)!=0);assert(nav_run.phase==NAV_RUN_TRACKING);
   assert(l==left&&r==right);if(l&&r)++moving;
   assert(!!(nav_run.range_warning_mask&(1U<<j))==(samples%7==0));
  }
 }
 assert(nav_run.phase==NAV_RUN_DONE && moving>10 && samples>40 && !range_reads);
 Start();lm=rm=0;
 while(nav_run.pose.x_mm<840){Advance(&lm,&rm);assert(nav_run.phase==NAV_RUN_TRACKING);}
 NavRun_Configure(gains,700);
 for(unsigned i=0;i<20;++i)Advance(&lm,&rm);
 assert((nav_run.left_target+nav_run.right_target)*.5f<=700.01f);
 assert(NavRun_WantsScan() && fmaxf(fabsf(nav_run.left_target),fabsf(nav_run.right_target))>50);
 vl53_test[1].ready=0;Advance(&lm,&rm);assert(nav_run.range_warning_mask&2);
 vl53_test[1].ready=1;Submit(1,500,1);assert(!(nav_run.range_warning_mask&2));
 Submit(1,500,0);
 uint32_t epoch=Nav_RouteEpoch();
 /* Sensor 1 sees the mapped obstacle centred at (1250,850). */
 nav_run.pose=(FollowPose){1150,850,.2181661565f};
 Submit(1,100,1);Submit(1,100,1);
 assert(nav_run.phase==NAV_RUN_TRACKING && Nav_RouteEpoch()==epoch);
 /* Confirmation, noise and rejoin cases: obstacle_rejoin_test.c. */
 nav_run.pose=(FollowPose){1197,706,-24*ROBOT_PI/180};
 Submit(1,221,1);Submit(1,221,1);
 assert(nav_run.phase==NAV_RUN_TRACKING && Nav_RouteEpoch()==epoch);
 Submit(1,59,1);assert(nav_run.phase==NAV_RUN_SCANNING && !left && !right);
 mpu_test.gz_dps=0;for(unsigned i=0;i<10;++i)Step();
 Submit(1,500,1); /* a clear shot only counts toward noise */
 assert(nav_run.phase==NAV_RUN_SCANNING && Nav_RouteEpoch()==epoch);
 Submit(1,59,1);
 assert(nav_run.phase==NAV_RUN_REPLANNING && Nav_RouteEpoch()!=epoch && !left && !right);
 /* A sealed exit allows only the reachable partial curve.. */
 unsigned following=0,legs=0;
 for(unsigned i=0;i<2000&&nav_run.phase!=NAV_RUN_FAULT&&nav_run.phase!=NAV_RUN_DONE;++i){
  if(nav_run.phase==NAV_RUN_REPLANNING){
   /* Recovery may rebuild the measured map. */
   uint8_t sealed=nav_run.replans==0;
   for(unsigned x=48;x<NAV_COLS;++x)Nav_SetDynamic(x,0,sealed);
   Nav_SetDynamic(NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y,sealed);
  }
  Advance(&lm,&rm);
  if(nav_run.phase==NAV_RUN_TRACKING)Submit(1,500,1);
  if(nav_run.phase==NAV_RUN_TRACKING && nav_run.avoid_stage==NAV_AVOID_PARTIAL && (left||right))++following;
  if(nav_run.phase==NAV_RUN_REPLANNING && nav_run.avoid_stage==NAV_AVOID_PLANNING && !left && !right)legs=nav_run.replans;
 }
 assert(following>10&&legs>=1);
 assert(nav_run.phase==NAV_RUN_DONE && nav_run.error==NAV_RUN_OK && !left && !right && nav_run.replans>=2);
 assert(nav_run.pose.y_mm<=NAV_GOAL_Y_MM+8&&nav_run.waypoint==nav_run.length);
 Step();assert(nav_run.phase==NAV_RUN_DONE && !left && !right); NavRun_Enable(0);NavRun_ReportBegin();NavRun_ShotEnded(0);assert(!NavRun_WantsScan()&&!left&&!right);
 RouteCorridor();
 /* Dashboard example: (130.2,53.9) cm, one measured cell near (132,27) cm. */
 Nav_Init();Nav_SetDynamic(52,10,1);
 NavCell from={52,21},end;uint8_t reaches_goal;
 assert(Nav_ReachableEndpoint(from,&end,&reaches_goal)&&reaches_goal);
 assert(end.x==63&&end.y==3);
 uint16_t n=0;NavCell partial_path[NAV_RUN_PATH_CAPACITY];
 assert(Nav_Plan(from,end,partial_path,NAV_RUN_PATH_CAPACITY,&n)==NAV_OK);
 assert(PathFollow_BuildRejoin(partial_path,n,(NavXY){1302,539},
        (NavXY){1587.5f,NAV_GOAL_Y_MM},NAV_ROUTE_GUIDES)>1);
 puts("PASS: moving scans from the start, invalid samples warn/recover, confirmed obstacle replans, finish and STOP.");
}
