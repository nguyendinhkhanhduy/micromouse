#include <assert.h>
#include <stdio.h>
#include "wheel_pid.h"
#include "n20_duty.h"
int main(void){
 /* Approximate the reported curve snapshot: large retained I, low target, measured speed still much higher. */
 WheelPID curve={.integral=20.15f,.output=15.21f,.previous_speed=32.1f};
 WheelPID ordinary=curve;
 WheelPID_UnwindOverspeed(&curve,7.4f,32.1f,.02f,.2f);
 assert(curve.integral<ordinary.integral&&curve.output==ordinary.output);
 float curve_duty=WheelPID_Step(&curve,7.4f,32.1f,.02f,.2f,.2f,0,50);
 float ordinary_duty=WheelPID_Step(&ordinary,7.4f,32.1f,.02f,.2f,.2f,0,50);
 assert(curve_duty<ordinary_duty&&curve_duty>=0);
 WheelPID steady={.integral=9,.output=9};
 WheelPID_UnwindOverspeed(&steady,30,30,.02f,.2f);assert(steady.integral==9);
 WheelPID_UnwindOverspeed(&steady,30,10,.02f,.2f);assert(steady.integral==9);
 WheelPID fast_ramp={0};
 float fast_output=WheelPID_StepRamp(&fast_ramp,700,0,.02f,.2f,.2f,0,100,60);
 assert(fast_output>0&&fast_output<=1.2001f&&fast_ramp.integral==0);
 float fast_previous=fast_output;
 for(unsigned i=0;i<200;++i){fast_output=WheelPID_StepRamp(&fast_ramp,700,0,.02f,.2f,.2f,0,100,60);assert(fast_output<=100&&fast_output-fast_previous<=1.2001f);fast_previous=fast_output;}
 assert(fast_output==100&&fast_ramp.integral==0);
 WheelPID fed={0};float fed_duty=0;
 for(unsigned n=0;n<10;++n)fed_duty=WheelPID_StepFeedForward(&fed,100,100,.02f,.2f,.2f,0,100,120,11);
 assert(fabsf(fed_duty-11)<.001f); /* No error: duty is the feed-forward. */
 for(unsigned n=0;n<600;++n){fed_duty=WheelPID_StepFeedForward(&fed,100,160,.02f,.2f,.2f,0,100,120,11);assert(fed_duty>=0&&fed_duty<=100);}
 assert(fed_duty==0&&fed.integral>=-11); /* Excess feed-forward is removed, never reversed. */
 fed=(WheelPID){0};float fed_before=0;
 for(unsigned n=0;n<100;++n){fed_duty=WheelPID_StepFeedForward(&fed,300,0,.02f,.2f,.2f,0,100,40,25);assert(fed_duty-fed_before<=.8001f);fed_before=fed_duty;}
 WheelPID limited={.integral=3,.output=2,.previous_speed=42};
 assert(WheelPID_LimitOutput(&limited,1)==1&&limited.integral==1);
 assert(limited.previous_speed==42); /* Governor retains measurement state. */
 WheelPID slow={.integral=2,.output=2},fast=slow;
 assert(fabsf(WheelPID_LimitSpeed(&slow,20,100,2)-.5f)<.001f);
 assert(fabsf(WheelPID_LimitSpeed(&fast,60,100,2)-1.5f)<.001f);
 assert(N20_DutyCompare(4200,1)==4&&N20_DutyCompare(4200,-1)==4);
 assert(N20_DutyCompare(4200,3)==13&&N20_DutyCompare(4200,10)==42);
 assert(N20_DutyCompare(4200,100)==420&&N20_DutyCompare(4200,1000)==4200);
 WheelPID left={0},right={0};float vl=0,vr=0,ul=0,ur=0;
 /* Different motor response, sampled at 50 Hz, with achievable target. */
 for(int i=0;i<1500;i++){
  ul=WheelPID_Step(&left,30,vl,.02f,.08f,.2f,0,10);
  ur=WheelPID_Step(&right,30,vr,.02f,.08f,.2f,0,10);
  vl+=.1f*(fmaxf(0,(ul-2)*5)-vl);
  vr+=.1f*(fmaxf(0,(ur-2)*4)-vr);
 }
 assert(fabsf(vl-30)<.2f&&fabsf(vr-30)<.2f&&ur>ul);
 WheelPID saturated={0};
 float previous=0;
 for(int i=0;i<10000;i++){
  float output=WheelPID_Step(&saturated,100,0,.02f,1,5,0,10);
  assert(output<=10&&output-previous<=.4001f);previous=output;
 }
 assert(fabsf(saturated.integral)<.001f);
 assert(WheelPID_Step(&saturated,0,0,.02f,1,5,0,10)==0);
 WheelPID derivative={.previous_speed=10};
 float before=WheelPID_Step(&derivative,10,10,.02f,0,0,.1f,10);
 float after=WheelPID_Step(&derivative,20,10,.02f,0,0,.1f,10);
 assert(before==after); /* No derivative kick on a target change. */
 WheelPID startup={0};
 assert(WheelPID_Step(&startup,0,0,.02f,.08f,.2f,0,10)==0);
 assert(WheelPID_Step(&startup,1.2f,0,.02f,.08f,.2f,0,10)<.2f);
 assert(WheelPID_Step(&startup,30,400,.02f,.08f,.2f,0,10)==0); /* Brake fast on overspeed. */
 puts("PASS: unequal motors converge, saturation does not wind up, D has no setpoint kick.");
}
