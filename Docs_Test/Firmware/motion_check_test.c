#include "motion_check.h"
#include "mpu_test.h"
#include "n20_test.h"
#include "robot_geometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
TIM_HandleTypeDef htim3,htim4;MockGPIO mock_gpio_b;
volatile MPU_TestState mpu_test;volatile N20_TestState n20_test;
static uint32_t tick;static int left,right,read_fail,disable_read,max_duty;
uint32_t HAL_GetTick(void){return tick;}
void N20_Test_Stop(void){left=right=0;mock_gpio_b.BSRR=GPIO_PIN_0<<16;}
void N20_SetDrive(int8_t l,int8_t r){left=l;right=r;assert(abs(l)<=10&&abs(r)<=10);if(abs(l)>max_duty)max_duty=abs(l);mock_gpio_b.BSRR=GPIO_PIN_0;}
HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t t){assert(t==10);if(disable_read)MotionCheck_Enable(0);return read_fail?HAL_ERROR:HAL_OK;}
static void Step(void){tick+=20;MotionCheck_WatchdogTick();MotionCheck_Task();}
static void Setup(int trial){
 tick=0;htim3.cnt=htim4.cnt=0;read_fail=disable_read=max_duty=0;
 n20_test.ready=1;mpu_test=(MPU_TestState){.ready=1,.valid=1,.az_g=1};
 MotionCheck_Prepare((uint8_t)trial);assert(!left&&!right&&motion_check.phase==1);MotionCheck_Enable(1);
 for(int i=0;i<300&&motion_check.phase==1;++i){Step();assert(!left&&!right);}
 assert(motion_check.phase==2);
}
static void Simulate(int kind){
 for(int i=0;i<100&&motion_check.phase<4;++i){
  if(motion_check.phase==2&&(left||right)&&kind!=4){
   if(motion_check.trial==0){htim3.cnt-=2;htim4.cnt+=2;mpu_test.gz_dps=0;}
   else{
    int d=motion_check.trial==1?2:-2;
    htim3.cnt+=d;htim4.cnt+=d;
    float mm=d*ROBOT_WHEEL_CIRCUMFERENCE_MM;
    mpu_test.gz_dps=(mm/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV+mm/ROBOT_LEFT_COUNTS_PER_WHEEL_REV)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI/.02f;
    if(kind==2)mpu_test.gz_dps=-mpu_test.gz_dps;
    if(kind==3)mpu_test.gz_dps*=2;
   }
  }else mpu_test.gz_dps=0;
  Step();
 }
 assert(motion_check.phase==4&&!left&&!right);
}
int main(void){
 Setup(0);Simulate(1);assert(motion_check.result==1&&motion_check.raw_left<0&&motion_check.raw_right>0);
 Setup(1);Simulate(1);assert(motion_check.result==1&&motion_check.encoder_deg>0&&motion_check.gyro_deg>0&&max_duty<=8);
 Setup(2);Simulate(1);assert(motion_check.result==1&&motion_check.encoder_deg<0&&motion_check.gyro_deg<0);
 Setup(1);Simulate(2);assert(motion_check.result==2);
 Setup(1);Simulate(3);assert(motion_check.result==3);
 Setup(0);Simulate(4);assert(motion_check.result==4);
 Setup(1);mpu_test.gz_dps=130;Step();assert(motion_check.phase==5&&motion_check.error==5&&!left&&!right);
 Setup(1);read_fail=1;Step();assert(motion_check.error==1&&!left&&!right);
 Setup(1);disable_read=1;Step();assert(motion_check.error==7&&!left&&!right);
 Setup(1);for(int i=0;i<5;++i)Step();tick+=100;MotionCheck_WatchdogTick();assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));MotionCheck_Task();assert(motion_check.error==4&&!left&&!right);
 Setup(1);htim3.cnt=10000;Step();assert(motion_check.error==6&&!left&&!right);
 Setup(0);Simulate(1);uint32_t end=motion_check.elapsed_ms;for(int i=0;i<100;++i)Step();assert(motion_check.phase==4&&motion_check.elapsed_ms==end&&!left&&!right);
 puts("PASS: forward/left/right pulses, sign/magnitude diagnosis, no movement, PWM/time bounds, overspeed, read error, stop during read, watchdog, encoder jump, no automatic restart.");
}