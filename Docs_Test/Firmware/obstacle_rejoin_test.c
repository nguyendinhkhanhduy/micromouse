/* Closed-loop host simulation. */
#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "obstacle_geometry.h"
#include <stdlib.h>
static float bx,by,map_dx,map_dy,yaw_error,bias,jitter;static unsigned floor4,floor5,spins; /* map_*, yaw_error: pose error seen by the beams */static int have_box;
static float lm,rm;
static float RectDistance(float x,float y,float cx,float cy){
 float dx=fmaxf(fabsf(x-cx)-50,0),dy=fmaxf(fabsf(y-cy)-50,0);return hypotf(dx,dy);
}
static unsigned Ray(unsigned s){
 static const float a[]={-57.5f,-12.5f,12.5f,57.5f},spread[]={-8,-4,0,4,8};
 unsigned best=1500; /* no near surface: a valid far range */float axis=nav_run.pose.yaw_rad+yaw_error+a[s]*ROBOT_PI/180;
 float ox=nav_run.pose.x_mm+60*cosf(axis),oy=nav_run.pose.y_mm+60*sinf(axis);
 for(unsigned k=0;k<5;++k){
  float c=cosf(axis+spread[k]*ROBOT_PI/180),d=sinf(axis+spread[k]*ROBOT_PI/180);
  for(unsigned r=0;r<400&&r<best;r+=2){
   float x=ox+r*c,y=oy+r*d;
   int hit=have_box&&RectDistance(x,y,bx,by)<=0;
   for(unsigned i=0;i<17&&!hit;++i)hit|=RectDistance(x-map_dx,y-map_dy,nav_fixed_obstacles[i].x_cm*10,nav_fixed_obstacles[i].y_cm*10)<=0;
   if(hit){best=r;break;}
  }
 }
 if(s==0&&floor4&&best>floor4)best=floor4+rand()%9;
 if(s==1&&floor5&&best>floor5)best=floor5-15+rand()%31;
 if(best<1500){float v=best+bias+jitter*((rand()%201)-100)/100;best=v<0?0:(unsigned)v;}
 return best;
}
static void Shot(unsigned s,unsigned mm,int valid);
static void Emit(unsigned s,unsigned mm,int valid){
 NavRun_ShotStarted(s);
 vl53_test[s].valid=valid;vl53_test[s].range_status=valid?0:5;vl53_test[s].mm=mm;
 NavRun_ShotEnded(s);
}
static void Shot(unsigned s,unsigned mm,int valid){Emit(s,mm,valid);}
static void Start(void){
 Setup();for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
 NavRun_Enable(0);NavRun_SetObstacleMode(1);NavRun_Prepare();NavRun_Enable(1);
 const uint32_t g[6]={80000,200000,0,80000,200000,0};NavRun_Configure(g,400);
 mpu_test.gz_dps=0;
 for(int i=0;i<3;++i)Step(); /* a previous run may first restore the fixed map */
 Calibrate();lm=rm=0;
}
static void Advance(void){
 float vl=nav_run.left_target,vr=nav_run.right_target;
 lm+=vl*.02f;rm+=vr*.02f;
 htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
 htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
 mpu_test.gz_dps=(vr-vl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
}
/* Drive until done/fault; returns the smallest axle-to-box distance seen. */
static float Run(int limit){
 static const unsigned order[]={0,1,2,3,1,2};unsigned k=0;float closest=1e9f;
 for(int i=0;i<limit&&nav_run.phase!=NAV_RUN_DONE&&nav_run.phase!=NAV_RUN_FAULT;++i){
  Advance();
  {static int was;int now=nav_run.phase==NAV_RUN_SCANNING&&nav_run.left_target&&nav_run.right_target;if(now&&!was)++spins;was=now;}
  if(nav_run.phase==NAV_RUN_REPLANNING)assert(!left&&!right);
  if(have_box)closest=fminf(closest,RectDistance(nav_run.pose.x_mm,nav_run.pose.y_mm,bx,by));
  if(i%2==0&&NavRun_WantsScan()){unsigned s=order[k++%6],r=Ray(s);Emit(s,r,r<2000);}
 }
 return closest;
}
static void To(float x){while(nav_run.pose.x_mm<x){Advance();assert(nav_run.phase==NAV_RUN_TRACKING);}}
static void Settle(void);
/* One proven false echo, then back to driving. */
static void Noise(void){Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);Settle();Shot(1,900,1);Shot(1,900,1);assert(nav_run.phase==NAV_RUN_TRACKING);}
static void Settle(void){mpu_test.gz_dps=0;for(int i=0;i<10;++i)Step();}
/* The car turns away to check the surface. */
static void Probe(unsigned s,unsigned mm){
 float yaw=nav_run.pose.yaw_rad,most=0;
 for(int i=0;i<600&&nav_run.phase==NAV_RUN_SCANNING;++i){
  Advance();most=fmaxf(most,fabsf(remainderf(nav_run.pose.yaw_rad-yaw,2*ROBOT_PI)));
  if(i%3==0&&nav_run.phase==NAV_RUN_SCANNING){NavRun_ShotStarted(s);vl53_test[s].valid=1;vl53_test[s].range_status=0;vl53_test[s].mm=mm?mm:900;NavRun_ShotEnded(s);}
 }
 if(most>0)assert(most>1.1345f&&most<2.62f&&fabsf(remainderf(nav_run.pose.yaw_rad-yaw,2*ROBOT_PI))<.2f);
}
static void Plan(void){for(int i=0;i<60&&nav_run.phase==NAV_RUN_REPLANNING;++i){Step();assert(nav_run.phase!=NAV_RUN_REPLANNING||(!left&&!right));}}
static void Place(float x,float y,float deg){nav_run.pose=(FollowPose){x,y,deg*ROBOT_PI/180};}
static void Curve(void){
 uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);assert(c>=2);
 assert(hypotf(q[0].x_mm-nav_run.pose.x_mm,q[0].y_mm-nav_run.pose.y_mm)<.01f);
 /* any crossing of the open finish line, not only the fixed goal point. */
 assert(q[c-1].x_mm>=NAV_EXIT_OPEN_X0_MM+NAV_CLEARANCE_MM-.01f&&q[c-1].x_mm<=NAV_EXIT_OPEN_X1_MM-NAV_CLEARANCE_MM+.01f&&
        fabsf(q[c-1].y_mm-NAV_GOAL_Y_MM)<.01f);
 for(unsigned i=1;i<c;++i)assert(Nav_SegmentClear(q[i-1].x_mm,q[i-1].y_mm,q[i].x_mm,q[i].y_mm,NAV_CLEARANCE_MM));
 float r=PathFollow_MinRadius();assert(r==0||r>=59.9f);
 if(nav_run.avoid_stage==NAV_AVOID_REJOINED){
  float best=1e9f;
  for(unsigned i=0;i<c;++i)best=fminf(best,hypotf(q[i].x_mm-nav_run.rejoin_x_mm,q[i].y_mm-nav_run.rejoin_y_mm));
  assert(best<40); /* the corner at the rejoin point is rounded */
 }
}
/* Could the whole box be passed at all, knowing its full shape? */
static int Passable(void){
 static NavCell p[256];uint16_t n;Nav_Init();
 for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x)
  if(fabsf(x*25+12.5f-bx)<62.4f&&fabsf(y*25+12.5f-by)<62.4f)Nav_SetDynamic((uint8_t)x,(uint8_t)y,1);
 return Nav_Plan((NavCell){40,31},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},p,256,&n)==NAV_OK;
}
static void Show(const char *label){
 printf("%s: phase %d diag %u stage %u start %u tried %u blocked %u nopath %u curve %u rejoin %ld,%ld\n",label,nav_run.phase,
  nav_run.replan_result,nav_run.avoid_stage,nav_run.avoid_start,nav_run.avoid_tried,nav_run.avoid_blocked,
  nav_run.avoid_no_path,nav_run.avoid_curve,(long)nav_run.rejoin_x_mm,(long)nav_run.rejoin_y_mm);
}
static void CheckEscapeInterrupted(float x,float y,float yaw,unsigned sensor,unsigned mm,int sealed){
 Start();To(1100);Place(x,y,yaw);Shot(sensor,mm,1);Settle();Shot(sensor,mm,1);Shot(sensor,mm,1);
 assert(nav_run.phase==NAV_RUN_REPLANNING);
 if(sealed)for(int col=48;col<NAV_COLS;++col)Nav_SetDynamic((uint8_t)col,1,1);
 Plan();assert(nav_run.avoid_stage==NAV_AVOID_PARTIAL&&nav_run.avoid_tried==0);
 for(unsigned i=0;i<2500;++i){
  Advance();
  if(!sealed&&nav_run.left_target>0&&nav_run.right_target>0){
   NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
   uint32_t epoch=Nav_RouteEpoch();
   for(int tick=0;tick<30;++tick)Step();
   assert(Nav_RouteEpoch()==epoch&&mock_gpio_b.BSRR==(GPIO_PIN_0<<16));return;
  }
  if(sealed&&nav_run.phase==NAV_RUN_REPLANNING){
   assert(!left&&!right&&nav_run.pose.y_mm>0);return;
  }
  assert(nav_run.phase==NAV_RUN_TRACKING);
 }
 assert(0&&"escape neither cancelled nor replanned");
}
/* JSON lines for Docs_Test/Web/rejoin.test.mjs: same pose and cells in both. */
static void Reference(void){
 unsigned escape_runs=0;
 for(int k=0;k<28;++k)for(unsigned mm=30;mm<=290;mm+=10)for(unsigned s=1;s<3;++s){
  Start();To(1100);uint16_t c;const NavCurvePoint *q=PathFollow_Curve(&c);
  const NavCurvePoint *at=q+(c*(58+3*(k%14)+k/14))/100;
  float yaw=at->heading_rad*180/ROBOT_PI;
  Place(at->x_mm+(k%3-1)*4,at->y_mm+(k%2)*3,yaw);
  Shot(s,mm,1);
  if(nav_run.phase!=NAV_RUN_SCANNING)continue;
  Settle();Shot(s,mm,1);Shot(s,mm,1);Probe(s,0);if(nav_run.phase!=NAV_RUN_REPLANNING)continue;
  float x=nav_run.pose.x_mm,y=nav_run.pose.y_mm;long ox=nav_run.obstacle_x_mm,oy=nav_run.obstacle_y_mm;
  Plan();
  if(nav_run.avoid_stage==NAV_AVOID_KEPT)continue;
  /* while it backs up the stage reads BACKING. */
  unsigned decided=nav_run.avoid_stage;
  if(decided==NAV_AVOID_BACKING){
   if(nav_run.plan_result==NAV_OK&&nav_run.avoid_curve)decided=NAV_AVOID_CURVE_REJECTED;
   else if(nav_run.avoid_no_path)decided=NAV_AVOID_NO_PATH;
   else decided=Nav_SegmentClear(x,y,x,y,NAV_CLEARANCE_MM)?NAV_AVOID_START_BLOCKED:NAV_AVOID_POSE_UNSAFE;
  }
  printf("{\"x\":%.9g,\"y\":%.9g,\"ox\":%ld,\"oy\":%ld,\"cells\":[",x,y,ox,oy);
  int first=1;
  for(int yy=0;yy<NAV_ROWS;++yy)for(int xx=0;xx<NAV_COLS;++xx){
   float cx=xx*25+12.5f,cy=yy*25+12.5f;
   if(!Nav_NearDynamic(cx,cy,0))continue;
   printf("%s[%d,%d]",first?"":",",xx,yy);first=0;
  }
  printf("],\"plan\":[%u,%u,%u,%u,%u,%u,%ld,%ld],\"length\":%.4f}\n",decided,nav_run.avoid_start,nav_run.avoid_tried,
   nav_run.avoid_blocked,nav_run.avoid_no_path,nav_run.avoid_curve,(long)nav_run.rejoin_x_mm,(long)nav_run.rejoin_y_mm,
   nav_run.replan_result==2?PathFollow_Length():0);
  if(decided==NAV_AVOID_PARTIAL&&nav_run.avoid_tried==0){
   unsigned driving_prefix=0;
   for(unsigned i=0;i<2500&&nav_run.phase==NAV_RUN_TRACKING;++i){
    Advance();
    if(nav_run.avoid_stage==NAV_AVOID_PARTIAL&&nav_run.left_target>0&&nav_run.right_target>0)++driving_prefix;
   }
   if(nav_run.phase!=NAV_RUN_DONE)fprintf(stderr,"escape from %.1f %.1f: stage %u phase %u error %u at %.1f %.1f, %u forward ticks\n",x,y,nav_run.avoid_stage,nav_run.phase,nav_run.error,nav_run.pose.x_mm,nav_run.pose.y_mm,driving_prefix);
   assert(driving_prefix>0&&nav_run.phase==NAV_RUN_DONE&&nav_run.pose.y_mm<NAV_GOAL_Y_MM+5);
   assert(nav_run.avoid_tried==0&&nav_run.replans==2);
   if(escape_runs==0){
    CheckEscapeInterrupted(x,y,yaw,s,mm,0);
    CheckEscapeInterrupted(x,y,yaw,s,mm,1);
   }
   ++escape_runs;
  }
 }
 assert(escape_runs>=4);
}
int main(int argc,char **argv){
 if(argc>1&&argv[1][0]=='j'){Reference();return 0;}
 /* Full clearance applies to tape, both fixed blocks and measured cells. */
 Nav_Init();
 assert(!Nav_SegmentClear(1262.5f,612.5f,1262.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 assert(Nav_SegmentClear(1312.5f,612.5f,1312.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 Nav_SetDynamic(NAV_LANE_CELL_X+2,10,1);
 assert(!Nav_SegmentClear(1312.5f,612.5f,1312.5f,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM));
 /* J5 cases of the report: the decision must match the real-pose clearance. */
 const unsigned range[]={30,40,58};
 for(unsigned k=0;k<3;++k){
  Start();To(1150);Place(1197,706,-24);Shot(1,range[k],1);
  assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
  Settle();Shot(1,range[k],1);Shot(1,range[k],1);assert(nav_run.phase==NAV_RUN_REPLANNING);
  uint8_t clear=Nav_SegmentClear(1197,706,1197,706,NAV_CLEARANCE_MM);
  assert(Nav_IsBlocked(47,28)==(range[k]<58));
  Plan();printf("J5 %u mm, pose clear %u, ",range[k],clear);Show("result");
  if(!clear)assert((nav_run.avoid_stage==NAV_AVOID_POSE_UNSAFE||nav_run.avoid_stage==NAV_AVOID_BACKING)&&!left&&!right&&(nav_run.phase==NAV_RUN_FAULT||nav_run.phase==NAV_RUN_SCANNING)); /* SCANNING: about to back up */
  else{assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.replan_result==2&&nav_run.replans==1);Curve();}
 }
 /* Cell centre blocked but real pose clear: connect through a neighbour. */
 unsigned found=0;
 for(float x=1262;x<1300&&!found;x+=7)for(float y=640;y<740&&!found;y+=7)for(unsigned mm=34;mm<60&&!found;mm+=3){
  Start();To(1150);Place(x,y,-60);Shot(1,mm,1);
  if(nav_run.phase!=NAV_RUN_SCANNING)continue;
  Settle();Shot(1,mm,1);Shot(1,mm,1);
  if(nav_run.phase!=NAV_RUN_REPLANNING||!Nav_IsBlocked((int)(x/25),(int)(y/25))||!Nav_SegmentClear(x,y,x,y,78))continue;
  Plan();
  if(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_start==2){found=1;Curve();printf("neighbour start: pose %.0f,%.0f J5 %u, ",x,y,mm);Show("result");}
 }
 assert(found);
 /* log 1795625163389: valid J6 ranges around the false mark at (945,857). */
 Start();To(586);
 {
  uint32_t before=Nav_RouteEpoch();
  Place(586,896,24);Shot(2,143,1);
  Place(644,909,-.6f);NavRun_ShotStarted(2);
  vl53_test[2].valid=0;vl53_test[2].range_status=4;NavRun_ShotEnded(2);
  Place(706,896,-18.4f);Shot(2,165,1);
  Place(732,887,-20.4f);Shot(2,142,1);Shot(2,155,1);
  Advance();
  assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==before&&!nav_run.replans);
  Shot(2,900,1);Shot(2,900,1);
  for(unsigned k=0;k<12;++k)Advance();
  assert(nav_run.phase==NAV_RUN_TRACKING);
 }
 /* J6 tracking snapshots log 1795658859064, pose in mm / tenths of a degree. */
 {
  static const short rows[][4]={
   {696,901,-156,216},{714,895,-208,177},{730,888,-225,167},{745,882,-223,164},
   {760,876,-216,167},{776,870,-206,169},{790,865,-197,159},{804,860,-193,172},
   {818,855,-192,168},{832,850,-191,153},{846,845,-189,166},{860,840,-190,146},
   {874,836,-190,158},{887,831,-189,156},{900,827,-188,147},{914,822,-189,134},
   {927,817,-190,134},{941,813,-192,151},{954,808,-194,134}
  };
  const uint32_t gains[6]={200000,200000,0,200000,200000,0};
  float baseline[sizeof rows/sizeof rows[0]][2];
  for(unsigned replay=0;replay<2;++replay){
   Start();NavRun_SetLimits(200,1500);NavRun_Configure(gains,700);To(696);
   uint32_t before=Nav_RouteEpoch();
   for(unsigned k=0;k<sizeof rows/sizeof rows[0];++k){
    Place(rows[k][0],rows[k][1],rows[k][2]*.1f);Shot(2,replay?rows[k][3]:900,1);Advance();
    assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==before);
    if(!replay){baseline[k][0]=nav_run.left_target;baseline[k][1]=nav_run.right_target;}
    else{assert(fabsf(nav_run.left_target-baseline[k][0])<.01f);
         assert(fabsf(nav_run.right_target-baseline[k][1])<.01f);}
   }
  }
 }
 /* 28 mm of closure along J6 tracks a candidate without capping cruise. */
 Start();To(730);Place(730,890,-12.5f);Shot(2,160,1);
 Place(758,890,-12.5f);Shot(2,132,1);Advance();
 assert(nav_run.phase==NAV_RUN_TRACKING);
 float approach=(nav_run.left_target+nav_run.right_target)*.5f;
 assert(approach>85);
 /* The same standing surface inside the speed-dependent reserve stops the car before the fixed 60 mm band. */
 Start();To(1100);
 {
  float v=fmaxf(fabsf(nav_run.left_target),fabsf(nav_run.right_target));
  unsigned mm=(unsigned)(OBSTACLE_DANGER_MM+v*(OBSTACLE_STOP_LATENCY_FORWARD_S+OBSTACLE_STOP_COAST_S))+8;
  assert(mm>OBSTACLE_DANGER_MM+OBSTACLE_CONFIRM_MM);
  FollowPose p=nav_run.pose;
  Shot(1,mm+29,1);assert(nav_run.phase==NAV_RUN_TRACKING);
  Place(p.x_mm+30*cosf(p.yaw_rad),p.y_mm+30*sinf(p.yaw_rad),p.yaw_rad*180/ROBOT_PI);
  Shot(1,mm,1);
  assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
  printf("early stop at %u mm, %.0f mm/s\n",mm,v);
 }
 /* A single 80 mm echo cannot impose the former 35 mm/s crawl. */
 Start();To(1100);{uint32_t e=Nav_RouteEpoch();Emit(1,221,1);Emit(1,900,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==e);
 Emit(1,80,1);Advance();assert(nav_run.phase==NAV_RUN_TRACKING&&e==Nav_RouteEpoch());
 assert((nav_run.left_target+nav_run.right_target)*.5f>35.1f);}
 /* Noise: one echo then two clear shots resumes without touching the map. */
 Start();To(1100);uint32_t epoch=Nav_RouteEpoch();
 Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);
 Shot(1,55,1); /* emitted before settling: ignored */
 assert(nav_run.phase==NAV_RUN_SCANNING&&Nav_RouteEpoch()==epoch);
 Settle();Shot(1,900,1);Shot(2,60,1);assert(nav_run.phase==NAV_RUN_SCANNING);Shot(1,900,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch&&nav_run.avoid_stage==NAV_AVOID_NOISE);
 StartMotion();
 /* Even after a false stop, distant echoes cannot trigger a new stop. */
 Start();To(1040);Noise();To(1060);
 Shot(1,250,1);Shot(2,250,1);assert(nav_run.phase==NAV_RUN_TRACKING);
 Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
 /* Persistent near noise ends in a reported stop, not endless stop-and-go. */
 Start();To(1100);
 {
  unsigned k=0;
  for(;k<9&&nav_run.phase==NAV_RUN_TRACKING&&!(nav_run.warning_flags&128);++k){
   Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING);Settle();Shot(1,900,1);Shot(1,900,1);
   for(int i=0;i<3&&nav_run.phase==NAV_RUN_TRACKING;++i)Advance();
  }
  assert(k>=OBSTACLE_NOISE_LIMIT&&nav_run.phase==NAV_RUN_TRACKING&&(nav_run.warning_flags&128)); /* J5 muted, run goes on */
  Shot(1,100,1);assert(nav_run.phase==NAV_RUN_TRACKING);
 }
 /* Sensor error, contradiction, silence while confirming: hold stopped. */
 /* Nothing within reach (status 2/4) three times at rest: noise, drive on. */
 Start();To(1100);Shot(1,55,1);Settle();
 for(int i=0;i<3;++i){assert(nav_run.phase==NAV_RUN_SCANNING);NavRun_ShotStarted(1);vl53_test[1].valid=0;vl53_test[1].range_status=4;NavRun_ShotEnded(1);}
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.avoid_stage==NAV_AVOID_NOISE);
 /* Scattering echoes cannot establish a map position. */
 Start();To(1100);epoch=Nav_RouteEpoch();Shot(1,55,1);Settle();for(int i=0;i<3;++i)Shot(1,30+25*(i&1),1);
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.avoid_stage==NAV_AVOID_CONFIRM_FAILED&&!left&&!right);
 assert(nav_run.replan_result==6&&Nav_RouteEpoch()==epoch);
 for(int c=0;c<3;c+=2){
  Start();To(1100);Shot(1,55,1);Settle();
  for(int i=0;i<3&&c<2;++i)Shot(1,c?30+25*(i&1):200,c);
  for(int i=0;i<120&&c==2;++i)Step();
  assert(nav_run.phase!=NAV_RUN_FAULT&&nav_run.error==NAV_RUN_OK); /* unconfirmed echoes no longer stop the run */
 }
 /* The zone is judged at the echo: car in square 3, surface past X=1200. */
 Start();To(1110);assert(nav_run.pose.x_mm<1120);
 {
  float a=nav_run.pose.yaw_rad+12.5f*ROBOT_PI/180;
  Shot(2,(unsigned)((1215-nav_run.pose.x_mm)/cosf(a)-60),1);
  assert(nav_run.phase==NAV_RUN_SCANNING);
 }
 Start();To(1000);Shot(1,55,1);assert(nav_run.phase==NAV_RUN_SCANNING); /* square 3 too */
 /* Squares 1-2: never a new obstacle, however near. */
 Start();epoch=Nav_RouteEpoch();for(int i=0;i<40;++i){Shot(1,120,1);Shot(2,120,1);Advance();}
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.pose.x_mm<500&&Nav_RouteEpoch()==epoch);
 /* A confirmed obstruction starts planning without a scan turn. */
 Start();To(1100);
 Shot(1,55,1);Settle();Shot(1,55,1);
 assert(nav_run.phase==NAV_RUN_REPLANNING&&!left&&!right);
 /* One random block by the rules: the first confirmation is kept and locks the map. */
 {
  float ax=(float)nav_run.obstacle_x_mm,ay=(float)nav_run.obstacle_y_mm;
  assert(Nav_NearDynamic(ax,ay,1));
  for(int k=0;k<400&&nav_run.phase==NAV_RUN_REPLANNING;++k)Step();
  assert(nav_run.phase==NAV_RUN_TRACKING);
  for(int k=0;k<400&&hypotf(nav_run.pose.x_mm-ax,nav_run.pose.y_mm-ay)<350&&nav_run.phase==NAV_RUN_TRACKING;++k)Advance();
  assert(nav_run.phase==NAV_RUN_TRACKING);
  uint32_t locked_epoch=Nav_RouteEpoch();
  for(int k=0;k<6;++k){Shot(1,100,1);Shot(2,90,1);Advance();}
  assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==locked_epoch);
  assert(Nav_NearDynamic(ax,ay,1));
  Shot(1,55,1); /* stops and checks at rest; a confirmed unknown surface then ends the run */
  assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
  Settle();Shot(1,55,1);
  /* confirmed unknown surface: added next to the block, unverified */
  assert(nav_run.avoid_stage==NAV_AVOID_WAIT_CLEAR&&!left&&!right); /* waited out first; locked_reflex_test covers the rest */
  assert(Nav_NearDynamic(ax,ay,1));
  printf("locked block (%.0f,%.0f): far echoes ignored, 55 mm forward echo checked at rest\n",ax,ay);
 }
 /* The finish-line search is never longer than the path to the fixed goal cell. */
 {
  static NavCell a[NAV_CELLS>1024?1024:NAV_CELLS],b[NAV_CELLS>1024?1024:NAV_CELLS];
  unsigned compared=0,shorter=0;
  Nav_ClearDynamic(); /* fixed map only; the previous case left a block */
  for(int y=6;y<NAV_ROWS-3;y+=3)for(int x=3;x<NAV_COLS-3;x+=3){
   uint16_t na=0,nb=0;NavCell s={(uint8_t)x,(uint8_t)y};
   if(Nav_IsBlocked(s.x,s.y))continue;
   NavResult ra=Nav_PlanToExit(s,a,sizeof a/sizeof a[0],&na),rb=Nav_Plan(s,(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},b,sizeof b/sizeof b[0],&nb);
   assert((ra==NAV_OK)==(rb==NAV_OK)||ra==NAV_OK);
   if(ra!=NAV_OK||rb!=NAV_OK)continue;
   float la=0,lb=0;
   for(unsigned k=1;k<na;++k)la+=hypotf(a[k].x-a[k-1].x,a[k].y-a[k-1].y);
   for(unsigned k=1;k<nb;++k)lb+=hypotf(b[k].x-b[k-1].x,b[k].y-b[k-1].y);
   assert(a[na-1].y==NAV_EXIT_CELL_Y&&la<=lb+1e-3f);
   ++compared;shorter+=la<lb-1e-3f;
  }
  assert(compared>50&&shorter>0);
  printf("finish line: %u starts, %u shorter than the fixed goal\n",compared,shorter);
 }
 /* Known surface: the fixed box centred at (1250,850). */
 Start();To(1100);epoch=Nav_RouteEpoch();Place(1150,850,12.5f);Shot(1,40,1);Shot(1,40,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch);
 /* Beside the route: keep driving with the current map. */
 Start();To(1230);Place(1300,690,-90);Step();
 {
  uint32_t before=Nav_RouteEpoch();
  Shot(3,160,1);Shot(3,160,1);
  assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==before);
  uint16_t c;PathFollow_Curve(&c);assert(c>2);
  for(int i=0;i<5;++i)Step();
  assert(nav_run.phase==NAV_RUN_TRACKING&&(left||right));
 }
 /* Planning waits for a shot in flight and announces that none may start. */
 Start();To(1100);Shot(1,55,1);Settle();Shot(1,55,1);Probe(1,0);assert(NavRun_Planning());
 active_shot_mock=2;epoch=Nav_RouteEpoch();for(int i=0;i<10;++i)Step();
 assert(nav_run.phase==NAV_RUN_REPLANNING&&Nav_RouteEpoch()==epoch&&!left&&!right);
 active_shot_mock=-1;Plan();assert(nav_run.phase==NAV_RUN_TRACKING&&!NavRun_Planning());
 /* STOP while confirming/planning: a finished plan must not restart motors. */
 Start();To(1100);Shot(1,55,1);Settle();Shot(1,55,1);Probe(1,0);assert(nav_run.phase==NAV_RUN_REPLANNING);
 NavRun_Enable(0);for(int i=0;i<20;++i){Step();assert(!left&&!right);}
 assert(nav_run.phase==NAV_RUN_REPLANNING);
 Start();To(1100);Shot(1,55,1);NavRun_Enable(0);Settle();Shot(1,55,1);
 assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
 /* P never reacts. */
 Start();NavRun_Enable(0);NavRun_SetObstacleMode(0);NavRun_Prepare();NavRun_Enable(1);for(int i=0;i<3;++i)Step();
 Calibrate();lm=rm=0;To(1100);
 epoch=Nav_RouteEpoch();Shot(1,100,1);Shot(1,100,1);assert(nav_run.phase==NAV_RUN_TRACKING&&epoch==Nav_RouteEpoch());
 /* Known map only: full O run without a stop. */
 have_box=0;Start();(void)Run(20000);Show("no box");
 assert(nav_run.phase==NAV_RUN_DONE&&!nav_run.replans&&nav_run.avoid_stage==NAV_AVOID_IDLE);
 /* The finish must be reached in spite of sideways error, never short of it. */
 for(int e=-30;e<=30;e+=15){
  Start();
  while(nav_run.phase==NAV_RUN_TRACKING&&nav_run.pose.y_mm>=100){Advance();}
  for(int i=0;i<3000&&nav_run.phase==NAV_RUN_TRACKING;++i){
   if(nav_run.pose.y_mm<NAV_GOAL_Y_MM+20)nav_run.pose.x_mm=NAV_GOAL_X_MM+e; /* slip sideways at the end */
   Advance();
  }
  assert(nav_run.phase==NAV_RUN_DONE&&!left&&!right);
  assert(nav_run.pose.y_mm<=NAV_GOAL_Y_MM+6&&nav_run.pose.y_mm>NAV_GOAL_Y_MM-20);
 }
 /* Pose error: the fixed blocks alone must not become new obstacles. */
 for(int k=0;k<24;++k){
  float e=k<8?15:k<16?25:35,a=k*ROBOT_PI/4;map_dx=e*cosf(a);map_dy=e*sinf(a);
  Start();(void)Run(20000);
  printf("pose error %.0f,%.0f: ",map_dx,map_dy);Show("");
  assert(nav_run.phase==NAV_RUN_DONE);
  if(k<16)assert(!nav_run.replans);
 }
 map_dx=map_dy=0;
 if(argc>2){
  for(int m=0;m<6;++m){
   yaw_error=(m==0?2:m==1?-2:0)*ROBOT_PI/180;bias=m==2?10:m==3?-10:0;jitter=m==4?10:0;if(m==5){jitter=8;bias=8;map_dx=-15;map_dy=-15;}
   Start();(void)Run(20000);assert(nav_run.phase==NAV_RUN_DONE&&!nav_run.replans);printf("disturb %d: ",m);Show("");
  }
  yaw_error=bias=jitter=0;
  for(int m=0;m<10;++m){
   floor5=m==9?137:0;floor4=m==9?155:0;
   float e=m>=8?0:25,a=m*ROBOT_PI/4;map_dx=e*cosf(a);map_dy=e*sinf(a);jitter=5;have_box=1;
   unsigned done=0,held=0,n=0,close=0;float worst=1e9f;
   for(int y=100;y<=1100;y+=60)for(int x=1260;x<=1740;x+=60){
    int overlap=0;bx=x;by=y;
    for(unsigned i=0;i<17;++i)overlap|=fabsf(nav_fixed_obstacles[i].x_cm*10+map_dx-bx)<100&&fabsf(nav_fixed_obstacles[i].y_cm*10+map_dy-by)<100;
    if(overlap)continue;
    ++n;Start();float c=Run(30000);worst=fminf(worst,c);
    if(c<67.3f){++close;printf("  close %d,%d %.0f phase %d\n",x,y,c,nav_run.phase);}
    if(nav_run.phase==NAV_RUN_DONE)++done;else ++held;
   }
   printf("sweep err %.0f,%.0f: %u done %u held %u close %u worst %.0f\n",map_dx,map_dy,n,done,held,close,worst);
   if(m<9)assert(worst>45&&done*4>n*2); /* body half width; phantoms would seal the field */
  }
  puts("PASS: disturbed sweeps.");return 0;
 }
 /* One distant J6 echo on the original route. */
 {
  Start();To(1240);
  while(nav_run.pose.y_mm>582&&nav_run.phase==NAV_RUN_TRACKING)Advance();
  float a=nav_run.pose.yaw_rad+12.5f*ROBOT_PI/180;
  float d=hypotf(1357-nav_run.pose.x_mm,382-nav_run.pose.y_mm);(void)a;
  unsigned mm=(unsigned)(d-60);
  nav_run.pose.yaw_rad=atan2f(382-nav_run.pose.y_mm,1357-nav_run.pose.x_mm)-12.5f*ROBOT_PI/180;
  assert(mm>=OBSTACLE_DANGER_MM);Shot(2,mm,1);
  assert(nav_run.phase==NAV_RUN_TRACKING&&!nav_run.replans);
  Advance();assert(nav_run.phase==NAV_RUN_TRACKING);
  Shot(2,900,1);Shot(2,900,1);
  assert(nav_run.phase==NAV_RUN_TRACKING);
  for(int i=0;i<4000&&nav_run.phase!=NAV_RUN_DONE&&nav_run.phase!=NAV_RUN_FAULT;++i)Advance();
  Show("picture");printf("  replans %u, end %.0f,%.0f\n",nav_run.replans,nav_run.pose.x_mm,nav_run.pose.y_mm);
  assert(nav_run.phase==NAV_RUN_DONE&&!nav_run.replans);
 }
 /* Second picture: a whole block near (1320,370). */
 for(int y=340;y<=420;y+=10)for(int x=1280;x<=1340;x+=20){
  have_box=1;bx=x;by=y;Start();float c=Run(60000);
  printf("block %d,%d near %.0f end %.0f,%.0f ",x,y,c,nav_run.pose.x_mm,nav_run.pose.y_mm);Show("");
  assert(c>45);
 }
 have_box=0;
 /* The sensors: J4/J5 always see the floor. */
 for(int k=0;k<6;++k){
  floor4=k&1?155:0;floor5=137;have_box=k>=2;bx=k<4?1300:1420;by=k<4?420:500;
  Start();spins=0;float c=Run(60000);printf("spins %u floor J5%s box %d,%d near %.0f travel %.0f: warn %d ",spins,floor4?" J4":"",have_box?(int)bx:0,have_box?(int)by:0,have_box?c:0,nav_run.travel_mm,nav_run.warning_flags);Show("");
  if(k<2)assert(nav_run.phase==NAV_RUN_DONE&&!spins&&!nav_run.replans); /* learned in squares 1-2 */
 }
 floor4=floor5=0;have_box=0;
 /* A box on the route in square 3 is found and never touched. */
 {
  static const short where[][2]={{700,900},{860,840},{1000,800},{1060,900}};
  have_box=1;
  for(unsigned k=0;k<sizeof where/sizeof *where;++k){
   bx=where[k][0];by=where[k][1];Start();float closest=Run(30000);
   printf("box %.0f,%.0f near %.0f replans %u ",bx,by,closest,nav_run.replans);Show("");
   assert(closest>=67.3f&&(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT));
  }
  have_box=0;
 }
 /* Sweep one hidden box over squares 4-5, as physical shape not map cells. */
 unsigned done=0,held=0,passable=0,detoured=0,close=0,total=0;have_box=1;
 int step=argc>1?atoi(argv[1]):120;
 for(int y=100;y<=1100;y+=step)for(int x=1260;x<=1740;x+=step){
  int overlap=0;bx=x;by=y;
  for(unsigned i=0;i<17;++i)overlap|=fabsf(nav_fixed_obstacles[i].x_cm*10-bx)<100&&fabsf(nav_fixed_obstacles[i].y_cm*10-by)<100;
  if(overlap)continue;
  ++total;Start();float closest=Run(30000);
  assert(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT);
  if(closest<67.3f)++close;
  if(nav_run.phase==NAV_RUN_DONE){
   ++done;if(nav_run.replans)++detoured;
   if(closest<67.3f)printf("CLOSE %d,%d: %.1f mm\n",x,y,closest);
  }else{
   ++held;assert(!left&&!right);
   int open=Passable();passable+=(unsigned)open;
   printf("HELD %s %d,%d err %d replans %u pose %.0f,%.0f near %.0f ",open?"PASSABLE":"sealed",x,y,nav_run.error,nav_run.replans,nav_run.pose.x_mm,nav_run.pose.y_mm,closest);Show("");
  }
 }
 printf("boxes %u: done %u (detoured %u), held stopped %u (%u passable), inside body radius %u\n",total,done,detoured,held,passable,close);
 puts("PASS: obstacle confirmation, safe start connection, rejoin planning, STOP and hidden-box sweep.");
}
