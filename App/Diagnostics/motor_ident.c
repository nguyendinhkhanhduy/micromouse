#include "motor_ident.h"
#include "main.h"
#include "n20_test.h"
#include "robot_geometry.h"
#include "avoid_test.h"
#include <math.h>
extern TIM_HandleTypeDef htim3,htim4;
volatile MotorIdentState motor_ident;
MotorIdentSample motor_ident_samples[MOTOR_IDENT_SAMPLES];
int32_t motor_ident_diag[15];
static volatile uint32_t started,last_tick;
static uint16_t previous_left,previous_right;
static int32_t left_counts,right_counts;
static int32_t duty;
static uint8_t driving;
static float window_distance[2],window_min[2],window_max[2];
static uint32_t window_ms;
static uint8_t window_moving[2];
static int32_t Delta(uint16_t now,uint16_t old){uint16_t d=(uint16_t)(now-old);return d<32768U?(int32_t)d:(int32_t)d-65536;}
static int32_t Sequence(unsigned k){
 if(motor_ident.speed_test){
  static const int32_t levels[20]={0,2000,5000,10000,20000,50000,100000,200000,500000,
   1000000,2000000,5000000,10000000,20000000,30000000,40000000,60000000,80000000,100000000,100000000};
  return k<MOTOR_IDENT_SAMPLES?levels[k/10]:0;
 }
 /* PWM percent x1e6. Continuous plateaus through the same fractional driver as PID. */
 static const int32_t levels[5]={2000,4000,3000,5000,2500};
 if(k>=MOTOR_IDENT_SAMPLES)return 0;
 return levels[k/40];
}
void MotorIdent_Init(void){motor_ident=(MotorIdentState){0};duty=driving=0;}
static uint8_t Request(uint8_t speed_test){
 if(motor_ident.latched||motor_ident.state==2)return 0;
 ++motor_ident.id;motor_ident.count=motor_ident.tx_index=0;motor_ident.reason=0;
 motor_ident.speed_warnings=0;
 motor_ident.speed_test=speed_test;
 for(unsigned i=0;i<2;++i){motor_ident.min_mm_s[i]=motor_ident.max_mm_s[i]=0;motor_ident.min_pwm_u6[i]=0;}
 for(unsigned i=0;i<15;++i)motor_ident_diag[i]=0;
 motor_ident.latched=1;motor_ident.requested=1;return 1;
}
uint8_t MotorIdent_Request(void){return Request(0);}
uint8_t MotorIdent_RequestSpeedTest(void){return Request(1);}
void MotorIdent_SpeedReport(int32_t v[12]){
 v[0]=motor_ident.state;v[1]=motor_ident.reason;v[2]=motor_ident.count;v[3]=duty;
 for(unsigned i=0;i<2;++i){v[4+i]=(int32_t)lroundf(motor_ident.min_mm_s[i]*10);v[6+i]=(int32_t)lroundf(motor_ident.max_mm_s[i]*10);v[8+i]=motor_ident.min_pwm_u6[i];}
 v[10]=(int32_t)(ROBOT_WHEEL_DIAMETER_MM*1000);v[11]=motor_ident.speed_test;
}
void MotorIdent_Stop(uint8_t reason){
 if(motor_ident.state==1||motor_ident.requested){
  GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
  motor_ident.requested=0;motor_ident.reason=reason;motor_ident.state=2;
 }
}
void MotorIdent_Rearm(void){motor_ident.latched=0;}
void MotorIdent_WatchdogTick(void){
 if(motor_ident.state==1&&(HAL_GetTick()-last_tick>=(motor_ident.speed_test?300U:100U)||
    HAL_GetTick()-started>=(motor_ident.speed_test?23000U:4500U)))MotorIdent_Stop(4);
}
void MotorIdent_Task(void){
 if(motor_ident.requested){
  N20_Test_Stop();driving=0;
  if(!n20_test.ready||!ROBOT_ENCODERS_CALIBRATED){motor_ident.requested=0;motor_ident.reason=5;motor_ident.state=2;return;}
  motor_ident.count=motor_ident.tx_index=0;motor_ident.reason=0;
  previous_left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);previous_right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  left_counts=right_counts=0;duty=0;last_tick=started=HAL_GetTick();
  duty=Sequence(0);
  /* STOP (UART ISR) or lease expiry (SysTick) may have run MotorIdent_Stop since the check above. */
  uint32_t irq=__get_PRIMASK();__disable_irq();
  if(motor_ident.requested&&motor_ident.state!=2){
   motor_ident.requested=0;motor_ident.state=1;
   driving=1;
   N20_SetDriveClosedLoop(duty/1000000.0f*AVOID_LEFT_POLARITY,duty/1000000.0f*AVOID_RIGHT_POLARITY);
  }
  __set_PRIMASK(irq);
 }
 if(motor_ident.state!=1){if(driving){N20_Test_Stop();driving=0;}return;}
 uint32_t now=HAL_GetTick(),dt=now-last_tick;if(dt<(motor_ident.speed_test?100U:20U))return;
 if(dt>(motor_ident.speed_test?150U:30U)){MotorIdent_Stop(4);N20_Test_Stop();driving=0;return;}
 uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
 int32_t dl=Delta(left,previous_left),dr=Delta(right,previous_right);
 int32_t jump_limit=motor_ident.speed_test?20000:200;
 if(dl>jump_limit||dl< -jump_limit||dr>jump_limit||dr< -jump_limit){MotorIdent_Stop(6);N20_Test_Stop();driving=0;return;}
 unsigned index=motor_ident.count;
 N20PWMReport pwm=N20_PWMReport();
 motor_ident_samples[index]=(MotorIdentSample){(uint16_t)dt,(int16_t)dl,(int16_t)dr,
     (int32_t)pwm.average_left_u6,(int32_t)pwm.average_right_u6};
 motor_ident.count=(uint16_t)(index+1);previous_left=left;previous_right=right;last_tick=now;
 left_counts+=dl;right_counts+=dr;
 float lm=left_counts*ROBOT_LEFT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
 float rm=right_counts*ROBOT_RIGHT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
 uint8_t reason=0;
 if(lm< -3||rm< -3)reason=9;
 else if(!motor_ident.speed_test&&fabsf(lm-rm)>20)reason=10;
 if(motor_ident.speed_test){
  unsigned phase=index%10;
  if(phase==5){window_ms=0;for(unsigned i=0;i<2;++i){window_distance[i]=0;window_min[i]=INFINITY;window_max[i]=0;window_moving[i]=1;}}
  if(phase>=5){
   float distances[2]={dl*ROBOT_LEFT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV,
    dr*ROBOT_RIGHT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV};
   window_ms+=dt;
   for(unsigned i=0;i<2;++i){
    float speed=distances[i]*1000/dt;window_distance[i]+=distances[i];
    window_min[i]=fminf(window_min[i],speed);window_max[i]=fmaxf(window_max[i],speed);
    if(distances[i]<=0)window_moving[i]=0;
   }
   if(phase==9)for(unsigned i=0;i<2;++i){
    float speed=window_distance[i]*1000/window_ms;
    /* Last 0.5 s: all five samples moving, spread <=30% or 2 counts/sample. */
    float quantization=2*ROBOT_WHEEL_CIRCUMFERENCE_MM/(i?ROBOT_RIGHT_COUNTS_PER_WHEEL_REV:ROBOT_LEFT_COUNTS_PER_WHEEL_REV)*1000/100;
    if(duty>0&&window_moving[i]&&window_max[i]-window_min[i]<=fmaxf(.3f*speed,quantization)&&
       (!motor_ident.min_mm_s[i]||speed<motor_ident.min_mm_s[i])){
     motor_ident.min_mm_s[i]=speed;motor_ident.min_pwm_u6[i]=duty;
    }
    if(index>=190)motor_ident.max_mm_s[i]=fmaxf(0,speed);
   }
  }
 }
 /* Unexpected acceleration was observed on the car. */
 if(fabsf((float)dl)*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV*1000/dt>350||fabsf((float)dr)*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV*1000/dt>350)
 {++motor_ident.speed_warnings;if(!motor_ident.speed_test&&!reason)reason=8;}
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(motor_ident.state==1){
  if(reason){
   int32_t values[15]={(int32_t)dt,dl,dr,duty,(int32_t)pwm.average_left_u6,
    (int32_t)pwm.average_right_u6,(int32_t)pwm.samples,(int32_t)pwm.period,
    (int32_t)pwm.compare_left,(int32_t)pwm.compare_right,(int32_t)pwm.ccmr1,
    (int32_t)pwm.ccmr2,(int32_t)pwm.ccer,(int32_t)pwm.cr1,(int32_t)pwm.bdtr};
   for(unsigned i=0;i<15;++i)motor_ident_diag[i]=values[i];
  }
  if(reason||motor_ident.count>=MOTOR_IDENT_SAMPLES){
   MotorIdent_Stop(reason);N20_Test_Stop();driving=0;
  }else{
   int32_t next=Sequence(motor_ident.count);
   if(next!=duty){N20_SetDriveClosedLoop(next/1000000.0f*AVOID_LEFT_POLARITY,next/1000000.0f*AVOID_RIGHT_POLARITY);duty=next;}
   driving=1;
  }
 }
 __set_PRIMASK(irq);
}
