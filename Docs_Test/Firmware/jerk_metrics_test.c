/* Longitudinal smoothness of the real path_follow.c on the terminal route
   (FW105). Host simulation only: first-order wheel lag with a synthetic
   deadband, encoder quantisation and the nav_run.c speed filter; it is not a
   model fitted to the car. First draft of this harness: Gemini.
   Build with -DJERK_LEGACY_FF to feed the wheels the FW104 way (derivative of
   the speed reference) when checking an older path_follow.c: FW104 (39231dc)
   fails here on chatter, FF step and RMS jerk.
   P and O mode share this follower; warning_only=1 and run_on=0 is the P
   setting (run_on only changes when a large deviation faults).
   argv: "report" prints without failing, "trace <case>" prints every tick. */
#include "path_follow.h"
#include "robot_geometry.h"
#include "wheel_pid.h"
#include "nav_run.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static NavCell path[256];
static int trace_case=-1,current_case; /* argv: trace <case> prints every tracking tick */
/* FW104 (39231dc) in this same harness, case order of main(): route time s,
   max tracking error mm, RMS jerk mm/s3. Re-measure if the model changes. */
/* main e3e3d28 (before the jerk limiter, FF from the speed difference) in this same harness, case order
   l*4+c*2+t: route time s, max tracking error mm, RMS jerk mm/s3, short reversals, max FF step (PWM points), reversals.
   Re-measure with -DJERK_LEGACY_FF against the old path_follow.c if the model or the route changes. */
static const float fw104[12][6]={
 {15.82f,8.55f,7613.0f,17.0f,14.72f,33.0f},
 {15.7f,8.04f,6114.0f,6.0f,10.54f,17.0f},
 {15.82f,8.24f,7181.0f,13.0f,16.58f,27.0f},
 {15.68f,7.75f,5588.0f,5.0f,10.54f,19.0f},
 {17.76f,6.6f,4344.0f,10.0f,6.45f,27.0f},
 {17.54f,6.43f,3900.0f,5.0f,5.53f,19.0f},
 {17.76f,6.6f,4344.0f,10.0f,6.45f,27.0f},
 {17.52f,6.14f,3833.0f,5.0f,5.68f,19.0f},
 {10.16f,21.12f,21293.0f,26.0f,22.73f,41.0f},
 {10.4f,23.05f,22236.0f,32.0f,20.93f,47.0f},
 {10.16f,21.12f,21293.0f,26.0f,22.73f,41.0f},
 {10.4f,23.05f,22236.0f,32.0f,20.93f,47.0f}};
typedef struct {
 float time_s,peak_mm_s,max_error_mm,rms_jerk,max_jerk,rms_yaw_jerk,max_ff_step,min_final_mm_s;
 unsigned accel_steps,flips,short_flips;uint8_t done;
} Metrics;
static Metrics Run(uint16_t n,float cruise,float tau,uint32_t curve,uint32_t accel,uint8_t o_mode){
 assert(PathFollow_SetLimits(curve,accel));
 /* o_mode: the O-mode set-up of NavRun_Prepare/NavRun_Task on main (fast zone to the finish,
    speed by room), with the route rebuilt after the mode is set as Prepare does. */
 PathFollow_SetGapSpeed(o_mode);PathFollow_SetFastZone(o_mode);
 assert(PathFollow_BuildTerminals(path,n)>0);
 PathFollower f;PathFollow_ResetTerminals(&f);f.warning_only=1; /* as NavRun_Prepare */
 FollowPose p={NAV_START_X_MM,NAV_TERMINAL_Y_MM,ROBOT_PI*.5f};
 const float dt=.02f,gain=15,cpm[2]={ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM,ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM};
 WheelPID wheel[2]={{0}};
 float velocity[2]={0},filtered[2]={0},previous[2]={0},travel[2]={0},last_ff[2]={0};long counts[2]={0};
 float last_speed=0,last_a=0,last_omega=0,last_yaw_accel=0,sum_j2=0,sum_y2=0;
 Metrics m={0};m.min_final_mm_s=1e9f;
 unsigned steps=0,samples=0,tracked=0,run=0;int sign=0;
 for(;steps<30000&&!f.done&&!f.fault;++steps){
  uint8_t aligning=f.aligning;
  PathFollow_ObserveWheels(&f,filtered[0],filtered[1]);
  PathFollow_StepTimed(&f,path,n,p,cruise,dt);
  if(f.fault||f.done)break;
  if(aligning!=f.aligning){wheel[0]=(WheelPID){0};wheel[1]=(WheelPID){0};previous[0]=previous[1]=0;}
#ifdef JERK_LEGACY_FF
  float ref_accel=WheelPID_Clamp((f.speed_mm_s-last_speed)/dt,-1500,1500);
#else
  float ref_accel=WheelPID_Clamp(f.accel_state,-1500,1500); /* as nav_run.c */
#endif
  uint8_t tracking=!f.aligning;
  if(tracking){
   float a=(f.speed_mm_s-last_speed)/dt,yaw_accel=(f.omega-last_omega)/dt;
   if(tracked){
    float j=(a-last_a)/dt,y=(yaw_accel-last_yaw_accel)/dt;
    if(fabsf(a-last_a)>300)++m.accel_steps;
    sum_j2+=j*j;sum_y2+=y*y;m.max_jerk=fmaxf(m.max_jerk,fabsf(j));++samples;
   }
   /* A flip ends a run of one sign. The route's accelerate/brake cycles are
      intended; a reversal that lasted under 0.2 s is chatter. */
   ++run;
   if(fabsf(a)>=50){int s=a>0?1:-1;if(sign&&s!=sign){++m.flips;if(run<10)++m.short_flips;}if(s!=sign)run=0;sign=s;}
   if(current_case==trace_case)printf("%6.2f idx %4u v %6.1f a %6.0f ff_a %6.0f flags %3u scale %.2f err %.2f flips %u/%u\n",
    steps*dt,f.curve_index,f.speed_mm_s,a,ref_accel,f.limit_flags,f.speed_scale,f.tracking_error_mm,m.flips,m.short_flips);
   last_a=a;last_yaw_accel=yaw_accel;++tracked;
   m.peak_mm_s=fmaxf(m.peak_mm_s,f.speed_mm_s);
   m.max_error_mm=fmaxf(m.max_error_mm,f.tracking_error_mm);
   float remaining=PathFollow_Length()-(Nav_CurveDistances()[f.curve_index]/10.0f);
   if(remaining<40)m.min_final_mm_s=fminf(m.min_final_mm_s,f.speed_mm_s);
  }
  last_speed=f.speed_mm_s;last_omega=f.omega;
  float reference[2]={f.left_mm_s,f.right_mm_s};
  for(unsigned i=0;i<2;++i){
   float ref=reference[i],direction=ref>0?1:-1;
   /* As WheelStep in nav_run.c: a sub-1 mm/s reference is stopped and resets. */
   if(fabsf(ref)<1){wheel[i]=(WheelPID){0};previous[i]=0;}
   else{if(ref*previous[i]<=0)wheel[i]=(WheelPID){.previous_speed=direction*filtered[i]};previous[i]=ref;}
   float ff=fmaxf(0,NAV_RUN_FF_BASE_PERCENT+NAV_RUN_FF_SPEED*fabsf(ref)+NAV_RUN_FF_ACCEL*ref_accel);
   if(tracking&&tracked>1)m.max_ff_step=fmaxf(m.max_ff_step,fabsf(ff-last_ff[i]));
   last_ff[i]=ff;
   float duty=fabsf(ref)<1?0:direction*WheelPID_StepFeedForward(&wheel[i],fabsf(ref),direction*filtered[i],dt,.2f,.2f,0,100,
    direction*filtered[i]>NAV_RUN_ROLLING_MM_S?NAV_RUN_FAST_RISE_PERCENT_PER_S:NAV_RUN_START_RISE_PERCENT_PER_S,ff);
   /* Synthetic load/deadband as in path_follow_test.c. */
   float aim=copysignf(fmaxf(0,(fabsf(duty)-(i?8.5f:8))*gain),duty);
   velocity[i]+=(dt/tau)*(aim-velocity[i]);
   travel[i]+=velocity[i]*dt;
   long c=lroundf(travel[i]*cpm[i]),delta=c-counts[i];counts[i]=c;
   filtered[i]=.7f*filtered[i]+.3f*(delta/cpm[i])/dt;
  }
  float ds=(velocity[0]+velocity[1])*.5f*dt,da=(velocity[1]-velocity[0])*dt/ROBOT_TRACK_WIDTH_MM;
  p.x_mm+=ds*cosf(p.yaw_rad+da*.5f);p.y_mm+=ds*sinf(p.yaw_rad+da*.5f);p.yaw_rad=remainderf(p.yaw_rad+da,2*ROBOT_PI);
 }
 m.done=f.done&&!f.fault&&hypotf(p.x_mm-NAV_GOAL_X_MM,p.y_mm-NAV_GOAL_Y_MM)<4;
 m.time_s=steps*dt;
 m.rms_jerk=samples?sqrtf(sum_j2/samples):0;m.rms_yaw_jerk=samples?sqrtf(sum_y2/samples):0;
 return m;
}
int main(int argc,char **argv){
 uint8_t report_only=argc>1&&(!strcmp(argv[1],"report")||!strcmp(argv[1],"trace"));
 if(argc>2&&!strcmp(argv[1],"trace"))trace_case=atoi(argv[2]);
 Nav_Init();uint16_t n=0;
 assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,n)>0);
 static const struct {uint32_t curve,accel;uint8_t o_mode;} limits[3]={{180,1000,0},{150,600,0},{PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX,1}};
 static const float cruise[2]={700,400},tau[2]={.08f,.15f};
 unsigned failures=0;
 printf("limits    cruise lag  | time s  peak  err mm | steps flips/short | jerk rms   max   | yaw jerk rms | FF step | final | vs main time, rms\n");
 for(unsigned l=0;l<3;++l)for(unsigned c=0;c<2;++c)for(unsigned t=0;t<2;++t){
  current_case=(int)(l*4+c*2+t);
  Metrics m=Run(n,cruise[c],tau[t],limits[l].curve,limits[l].accel,limits[l].o_mode);
  /* Targets vs main before the limiter: time +3 %, RMS jerk x0.6, tracking +0.5 mm, no more reversals, no larger
     feed-forward step, crawl floor kept; with the old limits also at most 5 PWM points of feed-forward step. */
  const float *b=fw104[current_case];
  uint8_t ok=m.done&&m.time_s<=1.03f*b[0]+1e-3f&&m.rms_jerk<=.6f*b[2]&&m.max_error_mm<=b[1]+.5f&&m.short_flips<=b[3]&&
   m.max_ff_step<=b[4]&&(limits[l].o_mode||m.max_ff_step<=5)&&m.flips<=b[5]&&m.min_final_mm_s>=PATH_FINAL_MIN_MM_S-.01f;
  printf("%3u/%4u  %4.0f   %.2f | %6.2f %5.0f  %5.2f | %4u  %4u/%-4u   | %6.0f %7.0f | %8.1f     | %5.2f   | %5.1f | %+5.1f%% x%.2f %s\n",
   limits[l].curve%100000,limits[l].accel,cruise[c],tau[t],m.time_s,m.peak_mm_s,m.max_error_mm,m.accel_steps,m.flips,m.short_flips,
   m.rms_jerk,m.max_jerk,m.rms_yaw_jerk,m.max_ff_step,m.min_final_mm_s,100*(m.time_s/b[0]-1),m.rms_jerk/b[2],ok?"":m.done?"<- FAIL":"<- FAIL (not done)");
  fflush(stdout);
  if(!ok)++failures;
 }
 assert(PathFollow_SetLimits((uint32_t)PATH_CURVE_MAX_MM_S,(uint32_t)PATH_STRAIGHT_ACCEL_MM_S2));
 if(!report_only)assert(!failures);
 puts(failures?"FAIL: smoothness acceptance":"PASS: every case completes; time<=main+3%, RMS jerk<=0.6 main, tracking<=main+0.5 mm, no more reversals or FF step than main (<=5 points with the old limits).");
 return report_only?0:failures!=0;
}
