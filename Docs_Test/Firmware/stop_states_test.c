/* STOP and lease expiry in every state of the O run that can hold or start motion. */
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
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
static void Place(float x,float y,float deg){nav_run.pose=(FollowPose){x,y,deg*ROBOT_PI/180};}
static void SealAhead(void){
 float px=nav_run.pose.x_mm,py=nav_run.pose.y_mm,c=cosf(nav_run.pose.yaw_rad),s=sinf(nav_run.pose.yaw_rad);
 int cx=(int)((px+75*c)/25),cy=(int)((py+75*s)/25);
 for(int dy=-4;dy<=4;++dy)for(int dx=-4;dx<=4;++dx){
  float x0=(cx+dx)*25.0f,y0=(cy+dy)*25.0f;
  float ex=fmaxf(fmaxf(x0-px,0),px-(x0+25)),ey=fmaxf(fmaxf(y0-py,0),py-(y0+25)),d=hypotf(ex,ey);
  if(d>=62&&d<=74&&((x0+12.5f)-px)*c+((y0+12.5f)-py)*s>0){Nav_SetDynamic((uint8_t)(cx+dx),(uint8_t)(cy+dy),1);return;}
 }
}
typedef enum {TRACKING,CONFIRM,PLANNING,LOCKED_CONFIRM,BACKING,BACK_WAIT,PARTIAL_PLAN,WAIT_CLEAR_STATE,STATES} State;
static const char *names[]={"tracking","confirming","planning","confirming after lock","reversing","waiting for still wheels","next partial leg","waiting for a surface to clear"};
static int Reach(State st){
 switch(st){
 case TRACKING:Start();while(nav_run.pose.x_mm<700){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}return 1;
 case CONFIRM:Start();while(nav_run.pose.x_mm<1100)Advance();Shot(1,55);return nav_run.phase==NAV_RUN_SCANNING;
 case PLANNING:Start();while(nav_run.pose.x_mm<1100)Advance();Shot(1,55);Settle();Shot(1,55);Shot(1,55);return nav_run.phase==NAV_RUN_REPLANNING;
 case LOCKED_CONFIRM:
  Start();while(nav_run.pose.x_mm<1100)Advance();Shot(1,55);Settle();Shot(1,55);Shot(1,55);
  for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
  {float ax=(float)nav_run.obstacle_x_mm,ay=(float)nav_run.obstacle_y_mm;
   for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-ax,nav_run.pose.y_mm-ay)<350&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();}
  if(nav_run.phase!=NAV_RUN_TRACKING)return 0;
  Shot(1,55);return nav_run.phase==NAV_RUN_SCANNING;
 case BACKING:case BACK_WAIT:
  Start();while(nav_run.pose.x_mm<1150)Advance();Place(1197,706,-24);Shot(1,30);Settle();Shot(1,30);Shot(1,30);
  for(int i=0;i<300;++i){
   Advance();
   if(st==BACKING&&nav_run.avoid_stage==NAV_AVOID_BACKING&&nav_run.left_target<0)return 1;
   if(st==BACK_WAIT&&nav_run.avoid_stage==NAV_AVOID_BACK_WAIT)return 1;
  }
  return 0;
 case PARTIAL_PLAN:
  Start();while(nav_run.pose.x_mm<840)Advance();Place(1197,706,-24);Shot(1,59);Settle();Shot(1,59);Shot(1,59);
  for(unsigned x=48;x<NAV_COLS;++x)Nav_SetDynamic(x,0,1);Nav_SetDynamic(NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y,1);
  for(int i=0;i<2000;++i){
   Advance();if(nav_run.phase==NAV_RUN_TRACKING)Shot(1,500);
   if(nav_run.phase==NAV_RUN_REPLANNING&&nav_run.replans>=1&&nav_run.avoid_stage==NAV_AVOID_PLANNING)return 1;
  }
  return 0;
 case WAIT_CLEAR_STATE:
  Start();while(nav_run.pose.x_mm<1100)Advance();Shot(1,55);Settle();Shot(1,55);Shot(1,55);
  {float ax=(float)nav_run.obstacle_x_mm,ay=(float)nav_run.obstacle_y_mm;
   for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
   for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-ax,nav_run.pose.y_mm-ay)<350&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();}
  if(nav_run.phase!=NAV_RUN_TRACKING)return 0;
  Shot(1,55);Settle();Shot(1,55);Shot(1,55);return nav_run.avoid_stage==NAV_AVOID_WAIT_CLEAR;
 default:return 0;
 }
}
int main(void){
 unsigned reached=0;
 for(unsigned s=0;s<STATES;++s){
  /* STOP / Enable(0): STBY low at once and nothing moves again. */
  if(!Reach((State)s)){printf("state %s: not reached by this scenario\n",names[s]);continue;}
  ++reached;
  NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
  float l=left,r=right;uint8_t phase=nav_run.phase;
  for(int i=0;i<40;++i){Advance();assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16)&&left==l&&right==r);}
  assert(nav_run.phase==phase||nav_run.phase==NAV_RUN_FAULT);
  /* Lease expiry: with the wheels driven the watchdog drops STBY and the run faults. */
  Reach((State)s);
  uint8_t driving_now=nav_run.left_target!=0||nav_run.right_target!=0;
  tick+=150;NavRun_WatchdogTick();
  if(driving_now)assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
  NavRun_Task();
  if(driving_now)assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_LOOP_TIMEOUT&&!left&&!right);
  printf("state %-26s: STOP ok, lease %s\n",names[s],driving_now?"faulted the run":"no motion without drive");
 }
 assert(reached==STATES); /* every state was reached, none silently skipped */
 puts("PASS: STOP and lease expiry hold in every state of the O run.");
 return 0;
}
