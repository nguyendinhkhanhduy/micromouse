#include "motion_check.h"
#include "main.h"
#include "mpu_test.h"
#include "n20_test.h"
#include "odometry.h"
#include "robot_geometry.h"
#include "avoid_test.h"
#include <math.h>
extern TIM_HandleTypeDef htim3,htim4;
volatile MotionCheckState motion_check;
static Odometry odo;
static volatile uint8_t enabled,driving,watchdog;
static volatile uint32_t heartbeat,pulse_started;
static uint32_t last_step,prepared,coast_started;
static float bias_sum,yaw_sign,previous_rate,ramp;
static uint8_t gyro_seeded;
static void Stop(void){driving=0;ramp=0;N20_Test_Stop();motion_check.left_pwm=motion_check.right_pwm=0;}
static void Fault(uint8_t e){Stop();motion_check.error=e;motion_check.phase=5;}
static int32_t Delta(uint16_t a,uint16_t b){uint16_t d=(uint16_t)(a-b);return d<32768?(int32_t)d:(int32_t)d-65536;}
void MotionCheck_Enable(uint8_t e){
 enabled=e;
 if(!e){driving=0;GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
  if(motion_check.phase>=1&&motion_check.phase<=3){motion_check.phase=5;motion_check.error=7;}
 }
}
void MotionCheck_WatchdogTick(void){
 if(driving&&(HAL_GetTick()-heartbeat>=100||HAL_GetTick()-pulse_started>=1000)){
  GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;driving=0;watchdog=1;
 }
}
void MotionCheck_Prepare(uint8_t trial){
 enabled=driving=watchdog=0;Stop();motion_check=(MotionCheckState){.trial=trial};
 if(trial>2||!n20_test.ready||!mpu_test.ready){Fault(1);return;}
 if(!Odometry_Reset(&odo,(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),(uint16_t)__HAL_TIM_GET_COUNTER(&htim4))){Fault(6);return;}
 last_step=prepared=HAL_GetTick();bias_sum=0;yaw_sign=1;previous_rate=0;gyro_seeded=0;
 motion_check.phase=1;
}
static void Result(void){
 float l=motion_check.left_mm,r=motion_check.right_mm,e=motion_check.encoder_deg,g=motion_check.gyro_deg;
 if(fabsf(l)<1&&fabsf(r)<1){motion_check.result=4;return;}
 if(motion_check.trial==0){
  motion_check.result=(l>1&&r>1)?1:5;return;
 }
 if(fabsf(e)<3||fabsf(g)<3){motion_check.result=6;return;}
 if(e*g<0){motion_check.result=2;return;}
 motion_check.result=fabsf(e-g)>fmaxf(5,fabsf(g)*.25f)?3:1;
}
void MotionCheck_Task(void){
 if(!enabled)return;
 if(watchdog){
  if(HAL_GetTick()-heartbeat>=100){Fault(4);return;}
  watchdog=0;Stop();coast_started=HAL_GetTick();motion_check.phase=3;
 }
 if(motion_check.phase==4||motion_check.phase==5){Stop();return;}
 uint32_t now=HAL_GetTick(),ms=now-last_step;
 if(ms<20)return;
 if(ms>100){Fault(4);return;}
 last_step=now;
 uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
 float before_l=odo.left_mm,before_r=odo.right_mm;
 int32_t raw_l=Delta(left,odo.previous_left),raw_r=Delta(right,odo.previous_right);
 Odometry_Update(&odo,left,right);
 if(MPU_Test_ReadNow(10)!=HAL_OK||!mpu_test.valid||!isfinite(mpu_test.gz_dps)){Fault(1);return;}
 float rate=(mpu_test.gz_dps-motion_check.bias_dps)*yaw_sign;
 if(motion_check.phase==1){
  if(now-prepared>21000){Fault(2);return;}
  if(now-prepared<1000)return;
  float g2=mpu_test.ax_g*mpu_test.ax_g+mpu_test.ay_g*mpu_test.ay_g+mpu_test.az_g*mpu_test.az_g;
  if(!isfinite(g2)||g2<.81f||g2>1.21f||fabsf(mpu_test.az_g)<.85f||fabsf(mpu_test.gx_dps)>5||fabsf(mpu_test.gy_dps)>5||fabsf(mpu_test.gz_dps)>5||fabsf(odo.left_mm)>.5f||fabsf(odo.right_mm)>.5f){
   motion_check.calibration_samples=0;bias_sum=0;return;
  }
  bias_sum+=mpu_test.gz_dps;
  if(++motion_check.calibration_samples>=100){
   motion_check.bias_dps=bias_sum/100;yaw_sign=mpu_test.az_g>0?1:-1;
   Odometry_Reset(&odo,left,right);pulse_started=now;previous_rate=0;gyro_seeded=1;
   motion_check.phase=2;
  }return;
 }
 motion_check.raw_left+=raw_l;motion_check.raw_right+=raw_r;
 motion_check.left_mm=odo.left_mm;motion_check.right_mm=odo.right_mm;
 motion_check.encoder_deg=(odo.right_mm-odo.left_mm)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;
 motion_check.gyro_deg+=gyro_seeded?(previous_rate+rate)*.5f*(ms/1000.0f):0;
 previous_rate=rate;gyro_seeded=1;
 if(fabsf(rate)>motion_check.peak_dps)motion_check.peak_dps=fabsf(rate);
 motion_check.elapsed_ms=now-pulse_started;
 if(fabsf(rate)>120){Fault(5);return;}
 if(fabsf(odo.left_mm-before_l)>20||fabsf(odo.right_mm-before_r)>20){Fault(6);return;}
 if(motion_check.phase==2&&(now-pulse_started>=1000||fmaxf(fabsf(odo.left_mm),fabsf(odo.right_mm))>=40)){
  Stop();coast_started=now;motion_check.phase=3;
 }
 if(motion_check.phase==3){
  Stop();if(now-coast_started>=300){Result();motion_check.phase=4;}return;
 }
 float max=motion_check.trial==0?10:8;ramp=fminf(max,ramp+10*ms/1000.0f);
 int8_t duty=(int8_t)lroundf(ramp),l=duty,r=duty;
 if(motion_check.trial==1)l=-duty;
 if(motion_check.trial==2)r=-duty;
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(enabled&&!watchdog){
  heartbeat=HAL_GetTick();
  if(l!=motion_check.left_pwm||r!=motion_check.right_pwm)N20_SetDrive(l*AVOID_LEFT_POLARITY,r*AVOID_RIGHT_POLARITY);
  motion_check.left_pwm=l;motion_check.right_pwm=r;driving=1;
 }
 __set_PRIMASK(irq);
}