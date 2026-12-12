/* two random blocks on the known spots (setups 1&3, 2&3, 1&4, 2&4). */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
#include "range_obstacle.h"
#include <stdlib.h>
#include <string.h>
static float lm,rm;
static int legacy; /* argument "legacy": behaviour, for comparison */
static int box[2]={-1,-1}; /* spot index of each hidden box, -1 none */
static float SpotX(unsigned k){return nav_random_spots[k].x_cm*10.0f;}
static float SpotY(unsigned k){return nav_random_spots[k].y_cm*10.0f;}
static float RectDistance(float x,float y,float cx,float cy){
 float dx=fmaxf(fabsf(x-cx)-50,0),dy=fmaxf(fabsf(y-cy)-50,0);return hypotf(dx,dy);
}
static unsigned Ray(unsigned s){
 static const float a[]={-57.5f,-12.5f,12.5f,57.5f},spread[]={-8,-4,0,4,8};
 unsigned best=1500; /* rays reach 1100 mm, past the 1000 mm gate */float axis=nav_run.pose.yaw_rad+a[s]*ROBOT_PI/180;
 float ox=nav_run.pose.x_mm+60*cosf(axis),oy=nav_run.pose.y_mm+60*sinf(axis);
 for(unsigned k=0;k<5;++k){
  float c=cosf(axis+spread[k]*ROBOT_PI/180),d=sinf(axis+spread[k]*ROBOT_PI/180);
  for(unsigned r=0;r<1100&&r<best;r+=2){
   float x=ox+r*c,y=oy+r*d;int hit=0;
   for(unsigned b=0;b<2&&!hit;++b)hit=box[b]>=0&&RectDistance(x,y,SpotX((unsigned)box[b]),SpotY((unsigned)box[b]))<=0;
   for(unsigned i=0;i<17&&!hit;++i)hit|=RectDistance(x,y,nav_fixed_obstacles[i].x_cm*10,nav_fixed_obstacles[i].y_cm*10)<=0;
   if(hit){best=r;break;}
  }
 }
 return best;
}
static void Emit(unsigned s,unsigned mm){
 NavRun_ShotStarted(s);vl53_test[s].valid=1;vl53_test[s].range_status=0;vl53_test[s].mm=mm;NavRun_ShotEnded(s);
}
static void Start(uint16_t speed,uint8_t fast){
 Setup();NavRun_SetRandomSpots(!legacy);for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_SetFastZone(fast);
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 const uint32_t g[6]={80000,200000,0,80000,200000,0};NavRun_Configure(g,speed);
 mpu_test.gz_dps=0;for(int i=0;i<3;++i)Step();Calibrate();lm=rm=0;
}
static void Advance(void){
 float vl=nav_run.left_target,vr=nav_run.right_target;
 lm+=vl*.02f;rm+=vr*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(vr-vl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
/* Drive until done/fault; closest axle-to-box distance per box. */
static void Run(int limit,float closest[2]){
 static const unsigned order[]={0,1,2,3,1,2};unsigned k=0;
 closest[0]=closest[1]=1e9f;
 for(int i=0;i<limit&&nav_run.phase!=NAV_RUN_DONE&&nav_run.phase!=NAV_RUN_FAULT;++i){
  Advance();
  if(nav_run.phase==NAV_RUN_REPLANNING)assert(!left&&!right);
  for(unsigned b=0;b<2;++b)if(box[b]>=0)
   closest[b]=fminf(closest[b],RectDistance(nav_run.pose.x_mm,nav_run.pose.y_mm,SpotX((unsigned)box[b]),SpotY((unsigned)box[b])));
  if(i%2==0&&NavRun_WantsScan()){unsigned s=order[k++%6];Emit(s,Ray(s));}
 }
}
static void BlockStamped(unsigned k){
 for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)assert(Nav_NearDynamic(SpotX(k)+sx*40,SpotY(k)+sy*40,1));
}
/* Part 1: a close echo from a pose aimed at a face point, confirmed at rest. */
static void Confirm(float x,float y,float fx,float fy){
 nav_run.pose=(FollowPose){x,y,atan2f(fy-y,fx-x)+.2181661565f}; /* sensor 1 looks 12.5 deg right */
 unsigned mm=(unsigned)lroundf(hypotf(fx-x,fy-y)-OBSTACLE_FACE_DISTANCE_MM);
 Emit(1,mm);
 if(nav_run.phase!=NAV_RUN_SCANNING){printf("no stop: phase %d, %u mm\n",nav_run.phase,mm);assert(0);}
 Settle();Emit(1,mm);Emit(1,mm);
}
int main(int argc,char **argv){
 legacy=argc>1&&!strcmp(argv[1],"legacy");
 if(!legacy){
 /* 1a. Spot 4 face seen close from the default route: the whole block, spot 3 empty. */
 Start(400,0);
 while(nav_run.pose.x_mm<1150){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}
 Confirm(1200,650,1300,590);
 assert(nav_run.phase==NAV_RUN_REPLANNING);
 assert(nav_run.spot_taken==8U&&nav_run.spot_free==4U&&nav_run.blocks_found==1);
 BlockStamped(3);assert(!Nav_NearDynamic(SpotX(2),SpotY(2),1));
 /* 1b. Not locked: a second block on spot 1 is recorded as well. */
 for(int i=0;i<2000&&nav_run.phase!=NAV_RUN_TRACKING&&nav_run.phase!=NAV_RUN_FAULT;++i)Advance();
 assert(nav_run.phase==NAV_RUN_TRACKING);
 Confirm(1290,690,1400,660);
 assert(nav_run.phase==NAV_RUN_REPLANNING);
 assert(nav_run.spot_taken==9U&&nav_run.spot_free==6U&&nav_run.blocks_found==2);
 BlockStamped(0);BlockStamped(3);
 puts("bookkeeping: ok");
 }

 /* Part 2: closed loop through each setup. */
 const int setups[4][2]={{0,2},{1,2},{0,3},{1,3}};
 const uint16_t speeds[]={200,400};
 const uint8_t fast[]={0,1};
 unsigned crashes=0,unfinished=0;
 for(unsigned n=0;n<4;++n)for(unsigned v=0;v<2;++v)for(unsigned f=0;f<2;++f){
  box[0]=setups[n][0];box[1]=setups[n][1];
  Start(speeds[v],fast[f]);
  float closest[2];Run(20000,closest);
  int crash=closest[0]<ROBOT_BODY_WIDTH_MM*.5f||closest[1]<ROBOT_BODY_WIDTH_MM*.5f;
  crashes+=crash;unfinished+=nav_run.phase!=NAV_RUN_DONE;
  printf("setup %d&%d %3u mm/s fast %u: phase %d err %d stage %2u, taken %c%c%c%c empty %c%c%c%c, blocks %u, replans %u, "
         "axle-box%d %.0f, axle-box%d %.0f mm%s, end (%.0f,%.0f)\n",
         box[0]+1,box[1]+1,speeds[v],fast[f],nav_run.phase,nav_run.error,nav_run.avoid_stage,
         nav_run.spot_taken&1?'1':'-',nav_run.spot_taken&2?'2':'-',nav_run.spot_taken&4?'3':'-',nav_run.spot_taken&8?'4':'-',
         nav_run.spot_free&1?'1':'-',nav_run.spot_free&2?'2':'-',nav_run.spot_free&4?'3':'-',nav_run.spot_free&8?'4':'-',
         nav_run.blocks_found,nav_run.replans,box[0]+1,closest[0],box[1]+1,closest[1],crash?" CRASH":"",
         nav_run.pose.x_mm,nav_run.pose.y_mm);
  /* a spot is never reported both taken and empty, and only real boxes are taken */
  assert(!(nav_run.spot_taken&nav_run.spot_free));
  if(!legacy)assert(!(nav_run.spot_taken&~((1U<<box[0])|(1U<<box[1]))));
 }
 printf("two_spot_test: %u crash(es), %u run(s) not finished of 16\n",crashes,unfinished);
 if(argc<2){assert(!crashes&&!unfinished);}
 return 0;
}
