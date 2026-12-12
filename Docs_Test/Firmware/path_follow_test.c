#include "path_follow.h"
#include "robot_geometry.h"
#include "wheel_pid.h"
#include "nav_run.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static NavCell path[256];
static uint8_t terminal_test,recovery_test;
static uint8_t run_on_test,body_clearance_test,skip_disturbance;
static uint8_t detour_tracking_test;
static FollowPose detour_tracking_start;
static float RectDistance(float x,float y,float x0,float y0,float x1,float y1){
 float dx=fmaxf(fmaxf(x0-x,0),x-x1),dy=fmaxf(fmaxf(y0-y,0),y-y1);return hypotf(dx,dy);
}
static void CheckGeometry(void){
 uint16_t count;const NavCurvePoint *q=PathFollow_Curve(&count);
 assert(count>100&&count<=NAV_CURVE_CAPACITY&&PathFollow_MinRadius()>=60);
 for(unsigned i=1;i<count;++i){
  float d=hypotf(q[i].x_mm-q[i-1].x_mm,q[i].y_mm-q[i-1].y_mm);
  assert(d<=4.01f&&isfinite(q[i].heading_rad)&&isfinite(q[i].curvature));
  if(d<.001f)assert(fabsf(remainderf(q[i].heading_rad-q[i-1].heading_rad,2*ROBOT_PI))<.001f);
  for(unsigned j=0;j<=8;++j){
   float t=j/8.0f,x=q[i-1].x_mm+t*(q[i].x_mm-q[i-1].x_mm),y=q[i-1].y_mm+t*(q[i].y_mm-q[i-1].y_mm);
   assert(x>78&&x<1722&&y>78&&y<1122);
   assert(RectDistance(x,y,600,0,1200,600)>77.99f);
   for(unsigned k=0;k<17;++k){
    float ox=nav_fixed_obstacles[k].x_cm*10.0f,oy=nav_fixed_obstacles[k].y_cm*10.0f;
    assert(RectDistance(x,y,ox-50,oy-50,ox+50,oy+50)>77.99f);
   }
  }
 }
}
static unsigned char sprint_test,fast_test;static unsigned last_steps;static float last_max;
static void Simulate(uint16_t n,float speed,float lag){
 PathFollower f;if(terminal_test)PathFollow_ResetTerminals(&f);else PathFollow_Reset(&f);f.finish_sprint=sprint_test;FollowPose p={terminal_test?NAV_START_X_MM:312.5f,terminal_test?NAV_TERMINAL_Y_MM:137.5f,ROBOT_PI*.5f};
 float vl=0,vr=0,min_wheel=1e9f,max_error=0,max_speed=0;unsigned steps=0,tracking=0,curving=0,slowing=0;uint8_t began=0;
 for(;steps<30000&&!f.done&&!f.fault;++steps){
  PathFollow_StepSpeed(&f,path,n,p,speed);
  if(!f.aligning&&!f.done&&!f.fault){
   began=1;++tracking;
   assert(f.left_mm_s>0&&f.right_mm_s>0); /* No pivot or waypoint STOP. */
   assert((fast_test||f.speed_mm_s<=speed+.001f)&&fabsf(f.omega)<=PATH_YAW_MAX_RAD_S+.001f);
   const NavCurvePoint *sample=PathFollow_Curve(NULL);
   if(fabsf(sample[f.curve_index].curvature)>PATH_GENTLE_CURVATURE)assert(f.speed_mm_s<=PATH_CURVE_MAX_MM_S+.001f);
   max_error=fmaxf(max_error,f.tracking_error_mm);max_speed=fmaxf(max_speed,f.speed_mm_s);
   if(f.speed_scale<.99f)++slowing;
   min_wheel=fminf(min_wheel,fminf(f.left_mm_s,f.right_mm_s));
   if(fabsf(f.left_mm_s-f.right_mm_s)>2)++curving;
  }else if(began&&!f.done)assert(!f.aligning);
  float blend=lag>0?fminf(1,.02f/lag):1;
  vl+=blend*(f.left_mm_s-vl);vr+=blend*(f.right_mm_s-vr);
  float ds=(vl+vr)*.5f*.02f,da=(vr-vl)/ROBOT_TRACK_WIDTH_MM*.02f;
  p.x_mm+=ds*cosf(p.yaw_rad+da*.5f);p.y_mm+=ds*sinf(p.yaw_rad+da*.5f);
  p.yaw_rad=remainderf(p.yaw_rad+da,2*ROBOT_PI);
 }
 last_steps=steps;last_max=max_speed;
 if(f.fault||!f.done)fprintf(stderr,"FAILED smooth %.0f lag %.2f at %.2f/%.2f index %u curve %u after %u fault %u\n",speed,lag,p.x_mm,p.y_mm,f.index,f.curve_index,steps,f.fault);
 assert(f.done&&!f.fault&&tracking>100&&curving>100);
 assert(hypotf(p.x_mm-(terminal_test?NAV_GOAL_X_MM:1312.5f),p.y_mm-(terminal_test?NAV_GOAL_Y_MM:137.5f))<3);
 assert(f.left_mm_s==0&&f.right_mm_s==0);
 assert(max_error<=5);if(speed==70)assert(max_speed>69);
 if(speed==300)assert(max_speed>100); /* The removed ceiling must stay removed. */
 if(speed==700)assert(max_speed>300&&max_speed<=700);
 printf("PASS: smooth %.0f mm/s lag %.2f reaches goal in %.1f s; actual reference peak %.1f mm/s, cross peak %.2f mm, %u adaptive ticks; %u tracking / %u curving, both forward (min %.2f).\n",speed,lag,steps*.02f,max_speed,max_error,slowing,tracking,curving,min_wheel);
}
static void SimulateClosedLoop(uint16_t n,float cruise,float gain,float tau){
 PathFollower f;if(terminal_test)PathFollow_ResetTerminals(&f);else PathFollow_Reset(&f);FollowPose p={terminal_test?NAV_START_X_MM:312.5f,terminal_test?NAV_TERMINAL_Y_MM:137.5f,ROBOT_PI*.5f};
 if(detour_tracking_test){
  assert(PathFollow_BindDetour(&f));p=detour_tracking_start;
  f.aligning=0;f.finish_sprint=1;f.speed_mm_s=500;
 }
 f.warning_only=recovery_test;f.run_on=run_on_test;
 float initial_speed=detour_tracking_test?500:0;
 WheelPID wheel[2]={{0}};
 float velocity[2]={initial_speed,initial_speed},filtered[2]={initial_speed,initial_speed},previous[2]={0};
 unsigned steps=0;float last_speed=initial_speed;
 float peak_error=0,peak_speed=0,peak_reference=0;
 for(;steps<30000&&!f.done&&!f.fault;++steps){
  if(!skip_disturbance&&recovery_test&&steps==60){
   p.x_mm-=12*sinf(p.yaw_rad);p.y_mm+=12*cosf(p.yaw_rad);
   p.yaw_rad+=.15f;
  }
  uint8_t aligning=f.aligning;PathFollow_ObserveWheels(&f,filtered[0],filtered[1]);PathFollow_ObserveYawRate(&f,(velocity[1]-velocity[0])/ROBOT_TRACK_WIDTH_MM);PathFollow_StepSpeed(&f,path,n,p,cruise);
  if(aligning!=f.aligning){wheel[0]=(WheelPID){0};wheel[1]=(WheelPID){0};previous[0]=previous[1]=0;}
  float reference[2]={f.left_mm_s,f.right_mm_s};
  float ref_accel=WheelPID_Clamp((f.speed_mm_s-last_speed)/.02f,-1500,1500);last_speed=f.speed_mm_s;
  for(unsigned i=0;i<2;++i){
   float ref=reference[i],direction=ref>0?1:-1;
   if(ref*previous[i]<=0)wheel[i]=(WheelPID){.previous_speed=direction*filtered[i]};
   previous[i]=ref;
   float ff=fmaxf(0,NAV_RUN_FF_BASE_PERCENT+NAV_RUN_FF_SPEED*fabsf(ref)+NAV_RUN_FF_ACCEL*ref_accel);
   float duty=fabsf(ref)<1?0:direction*WheelPID_StepFeedForward(&wheel[i],fabsf(ref),direction*filtered[i],.02f,.2f,.2f,0,100,
    direction*filtered[i]>NAV_RUN_ROLLING_MM_S?NAV_RUN_FAST_RISE_PERCENT_PER_S:NAV_RUN_START_RISE_PERCENT_PER_S,ff);
   /* Synthetic load/deadband, not a fitted model of the hardware. */
   float aim=copysignf(fmaxf(0,(fabsf(duty)-(i?8.5f:8))*gain),duty);
   velocity[i]+=(.02f/tau)*(aim-velocity[i]);
   filtered[i]=.7f*filtered[i]+.3f*velocity[i];
  }
  float ds=(velocity[0]+velocity[1])*.01f,da=(velocity[1]-velocity[0])*.02f/ROBOT_TRACK_WIDTH_MM;
  FollowPose before=p;
  p.x_mm+=ds*cosf(p.yaw_rad+da*.5f);p.y_mm+=ds*sinf(p.yaw_rad+da*.5f);p.yaw_rad=remainderf(p.yaw_rad+da,2*ROBOT_PI);
  if(body_clearance_test){
   float radius=.5f*hypotf(ROBOT_BODY_LENGTH_MM,ROBOT_BODY_WIDTH_MM);
   /* the default finish crosses the line slanted toward the forbidden region. */
   Nav_SetExitSlack(1);
   uint8_t clear=Nav_SegmentClearFixed(before.x_mm,before.y_mm,p.x_mm,p.y_mm,radius+fabsf(ds*da)*.125f);
   Nav_SetExitSlack(0);
   if(!clear){
    printf("BODY collision gain %.0f lag %.2f tick %u: %.3f/%.3f -> %.3f/%.3f radius %.4f\n",
           gain,tau,steps,before.x_mm,before.y_mm,p.x_mm,p.y_mm,radius+fabsf(ds*da)*.125f);
    fflush(stdout);
   }
   assert(clear);
  }
  peak_error=fmaxf(peak_error,f.tracking_error_mm);
  peak_speed=fmaxf(peak_speed,(velocity[0]+velocity[1])*.5f);peak_reference=fmaxf(peak_reference,f.speed_mm_s);
 }
 printf("Closed-loop %.0f gain %.0f lag %.2f: done %u fault %u index %u cross %.2f mm, %.1f s; peak ref/actual %.1f/%.1f\n",cruise,gain,tau,f.done,f.fault,f.index,peak_error,steps*.02f,peak_reference,peak_speed);
 fflush(stdout);
 assert(f.done&&!f.fault&&steps<30000);
 if(body_clearance_test)assert(peak_error<=PATH_RECOVERY_MAX_MM);
 else assert(peak_error<=(recovery_test?30:5));
 if(detour_tracking_test){
  uint16_t points;const NavCurvePoint *curve=PathFollow_Curve(&points);
  assert(hypotf(p.x_mm-curve[points-1].x_mm,p.y_mm-curve[points-1].y_mm)<4);
 }else assert(hypotf(p.x_mm-(terminal_test?NAV_GOAL_X_MM:1312.5f),p.y_mm-(terminal_test?NAV_GOAL_Y_MM:137.5f))<4);
}
int main(void){
 Nav_Init();uint16_t n=0;assert(Nav_Plan((NavCell){12,5},(NavCell){52,5},path,256,&n)==NAV_OK);
 assert(PathFollow_Build(path,n)>0);CheckGeometry();
 printf("Curve: %.1f mm, minimum radius %.1f mm\n",PathFollow_Length(),PathFollow_MinRadius());
 for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)SimulateClosedLoop(n,300,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);
 Simulate(n,30,0);Simulate(n,40,0);Simulate(n,50,0);Simulate(n,30,.08f);Simulate(n,40,.08f);Simulate(n,70,0);Simulate(n,70,.08f);Simulate(n,70,.12f);Simulate(n,70,.16f);Simulate(n,100,.08f);Simulate(n,300,0);Simulate(n,300,.08f);
 /* Recover while still inside the 5 mm envelope, without a pivot/STOP. */
 PathFollower recovery;PathFollow_Reset(&recovery);recovery.prepared=1;recovery.aligning=0;
 recovery.epoch=Nav_RouteEpoch();recovery.curve_index=15;recovery.speed_mm_s=70;
 const NavCurvePoint *reference=PathFollow_Curve(NULL);float tangent=reference[15].heading_rad;
 FollowPose off={reference[15].x_mm-4*sinf(tangent),reference[15].y_mm+4*cosf(tangent),tangent-.08f};
 PathFollow_StepSpeed(&recovery,path,n,off,70);
 assert(!recovery.fault&&!recovery.aligning&&recovery.speed_scale<=.351f);
 assert(recovery.speed_mm_s<=24.6f&&recovery.left_mm_s>0&&recovery.right_mm_s>0);
 off.x_mm=reference[15].x_mm-5.2f*sinf(tangent);off.y_mm=reference[15].y_mm+5.2f*cosf(tangent);
 PathFollow_StepSpeed(&recovery,path,n,off,70);assert(recovery.fault==3&&recovery.left_mm_s==0&&recovery.right_mm_s==0);
 /* High cruise must not cancel recovery when geometry limits curve speed. */
 uint16_t curve_n;reference=PathFollow_Curve(&curve_n);unsigned tight=0;
 for(unsigned i=1;i<curve_n;++i)if(fabsf(reference[i].curvature)>fabsf(reference[tight].curvature))tight=i;
 tangent=reference[tight].heading_rad;
 off=(FollowPose){reference[tight].x_mm-4*sinf(tangent),reference[tight].y_mm+4*cosf(tangent),tangent};
 PathFollower low={.prepared=1,.epoch=Nav_RouteEpoch(),.curve_index=tight,.speed_mm_s=300},high=low;
 float curve_cap=.334f*PATH_CURVE_YAW_RAD_S/fabsf(reference[tight].curvature); /* both cruises must exceed the geometric cap */
 PathFollow_StepSpeed(&low,path,n,off,curve_cap/.334f+30);PathFollow_StepSpeed(&high,path,n,off,curve_cap/.334f+200);
 assert(!low.fault&&!high.fault&&low.speed_mm_s>0&&high.speed_mm_s<=curve_cap);
 assert(fabsf(low.speed_mm_s-high.speed_mm_s)<.01f);
 PathFollower observed={.left_mm_s=7.4f,.right_mm_s=34.5f};
 PathFollow_ObserveWheels(&observed,52.1f,18.1f);
 assert(observed.wheel_speed_scale==PATH_LAG_SCALE_MIN); /* Floor, never near-stop. */
 PathFollower lagging={.prepared=1,.epoch=Nav_RouteEpoch(),.curve_index=tight,.speed_mm_s=60,.left_mm_s=7.4f,.right_mm_s=34.5f};
 FollowPose on={reference[tight].x_mm,reference[tight].y_mm,tangent};
 PathFollow_ObserveWheels(&lagging,52.1f,18.1f);PathFollow_StepSpeed(&lagging,path,n,on,70);
 assert(!lagging.fault&&lagging.lag_scale>=.969f&&lagging.lag_scale<1); /* One tick cannot drop the drive. */
 for(unsigned i=0;i<60;++i){lagging.left_mm_s=7.4f;lagging.right_mm_s=34.5f;PathFollow_ObserveWheels(&lagging,52.1f,18.1f);PathFollow_StepSpeed(&lagging,path,n,on,70);}
 assert(fabsf(lagging.lag_scale-PATH_LAG_SCALE_MIN)<.001f&&lagging.speed_mm_s>15);
 PathFollow_ObserveWheels(&observed,17.4f,44.5f);
 assert(observed.wheel_speed_scale==1); /* Common speed lag is not yaw lag. */
 PathFollower f;PathFollow_Reset(&f);FollowPose p={NAN,0,0};PathFollow_Step(&f,path,n,p);assert(f.fault&&f.left_mm_s==0);
 PathFollow_Reset(&f);p=(FollowPose){1000,1000,0};PathFollow_Step(&f,path,n,p);assert(f.fault&&f.left_mm_s==0);
 PathFollow_Reset(&f);PathFollow_Step(&f,0,0,p);assert(f.fault);
 PathFollow_Reset(&f);p=(FollowPose){312.5f,137.5f,0};PathFollow_StepSpeed(&f,path,n,p,NAN);assert(f.fault);
 PathFollow_Reset(&f);PathFollow_StepTimed(&f,path,n,p,30,.101f);assert(f.fault);
 assert(!PathFollow_Build(path,NAV_GUIDE_CAPACITY+1));
 PathFollow_Reset(&f);PathFollow_StepSpeed(&f,path,n,p,30);assert(!f.fault);
 Nav_SetDynamic(path[20].x,path[20].y,1);PathFollow_StepSpeed(&f,path,n,p,30);assert(f.fault&&f.left_mm_s==0&&f.right_mm_s==0);
 Nav_ClearDynamic();assert(!PathFollow_BuildTerminals(path,n));assert(Nav_Plan((NavCell){12,5},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);assert(PathFollow_BuildTerminals(path,n)>0);
 uint16_t total;const NavCurvePoint *term=PathFollow_Curve(&total);
 assert(term[0].x_mm==NAV_START_X_MM&&term[0].y_mm==NAV_TERMINAL_Y_MM);
 assert(term[total-1].x_mm==NAV_GOAL_X_MM&&term[total-1].y_mm==NAV_GOAL_Y_MM);
 /* Start near +Y, then blend left past the first boxes. */
 assert(fabsf(term[0].heading_rad-atan2f(305,7.5f))<1e-5f);
 for(unsigned i=0;term[i].y_mm<200;++i)assert(term[i].curvature==0);
 assert(fabsf(term[total-1].heading_rad+ROBOT_PI*.5f)<1e-5f);
 for(unsigned i=1;i<total;++i){
  assert(Nav_SegmentClear(term[i-1].x_mm,term[i-1].y_mm,term[i].x_mm,term[i].y_mm,NAV_CLEARANCE_MM));
  for(unsigned j=0;j<=8;++j){
   float t=j/8.0f,x=term[i-1].x_mm+t*(term[i].x_mm-term[i-1].x_mm),y=term[i-1].y_mm+t*(term[i].y_mm-term[i-1].y_mm);
   assert(y>=(x>600?NAV_GOAL_Y_MM:NAV_TERMINAL_Y_MM)&&x>78&&x<1722&&y<1122);
   if(y<=78)assert((x>=158&&x<=202)||(x>=1278&&x<=1322));
   assert(RectDistance(x,y,600,0,1200,600)>83);
   for(unsigned k=0;k<17;++k){float ox=nav_fixed_obstacles[k].x_cm*10.0f,oy=nav_fixed_obstacles[k].y_cm*10.0f;assert(RectDistance(x,y,ox-50,oy-50,ox+50,oy+50)>83);}
  }
 }
 terminal_test=1;Simulate(n,30,0);Simulate(n,300,.08f);
 Simulate(n,700,0);Simulate(n,700,.08f);
 /* finish_sprint: stronger straight ramp, same goal, tracking error and reference limits. */
 {Simulate(n,700,.08f);unsigned base=last_steps;sprint_test=1;Simulate(n,700,.08f);assert(last_steps<base);sprint_test=0;}
 /* Fast first squares: a low cruise still gets a much higher straight speed below x=1200. */
 {Simulate(n,300,.08f);unsigned base=last_steps;float peak=last_max;PathFollow_SetFastZone(1);fast_test=1;
  Simulate(n,300,.08f);assert(last_steps<base&&last_max>peak+50);PathFollow_SetFastZone(0);fast_test=0;}
 PathFollow_SetFastZone(1);for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)SimulateClosedLoop(n,300,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);PathFollow_SetFastZone(0);
 for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)SimulateClosedLoop(n,300,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);
 for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)SimulateClosedLoop(n,700,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);
 assert(!PathFollow_SetLimits(29,400)&&!PathFollow_SetLimits(120,1501));
 {const uint16_t *v=Nav_CurveSpeeds();uint16_t cn;const NavCurvePoint *q=PathFollow_Curve(&cn);
 for(unsigned pass=0;pass<2;++pass){uint32_t limit=pass?200:60;assert(PathFollow_SetLimits(limit,400));
  unsigned fastest=0;for(unsigned i=0;i<cn;++i)if(fabsf(q[i].curvature)>PATH_GENTLE_CURVATURE){assert(v[i]<=limit*10);if(v[i]>fastest)fastest=v[i];}
  assert(fastest>(pass?1400U:590U));}
 assert(PathFollow_SetLimits((uint32_t)PATH_CURVE_MAX_MM_S,(uint32_t)PATH_STRAIGHT_ACCEL_MM_S2));}
 /* automatic curve speed: the same closed-loop checks (yaw limit, tracking, completion) hold. */
 assert(PathFollow_SetLimits(PATH_CURVE_AUTO,600));
 SimulateClosedLoop(n,300,15,.16f);SimulateClosedLoop(n,700,15,.16f);SimulateClosedLoop(n,300,30,.3f);
 assert(PathFollow_SetLimits((uint32_t)PATH_CURVE_MAX_MM_S,(uint32_t)PATH_STRAIGHT_ACCEL_MM_S2));
 /* Full-speed settings (curve 500, ramp 1500, fast first squares). */
 recovery_test=1;assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));PathFollow_SetFastZone(1);
 SimulateClosedLoop(n,1500,15,.16f);SimulateClosedLoop(n,1500,30,.16f);PathFollow_SetFastZone(0); /* a plant with lag 0.30 s exceeds the 35 mm track fault at full speed */
 recovery_test=1;assert(PathFollow_SetLimits(200,1500));
 SimulateClosedLoop(n,700,15,.16f);SimulateClosedLoop(n,700,30,.16f);
 puts("PASS: exact X-axis terminals, continuous entry/exit, full obstacle clearance and PI route completion.");
 puts("PASS: curve clearance independently sampled, continuous heading, map/plan invalidation, bad pose/config and bounded path storage.");
}
