#include "straight_test.h"
#include "odometry.h"
#include "n20_test.h"
#include "robot_geometry.h"
#include "avoid_test.h"
#include "mpu_test.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
TIM_HandleTypeDef htim3,htim4;
MockGPIO mock_gpio_b;
volatile N20_TestState n20_test;
static uint32_t tick;
static int left_drive,right_drive,fail_init,fail_imu;
volatile MPU_TestState mpu_test;
void MPU_Test_Init(void) { mpu_test=(MPU_TestState){.ready=1,.az_g=1,.gz_dps=0.5f}; }
HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t timeout) {
 assert(timeout==5); mpu_test.valid=!fail_imu;
 return fail_imu?HAL_ERROR:HAL_OK;
}
uint32_t HAL_GetTick(void){return tick;}
void N20_Test_Init(void){n20_test.ready=!fail_init;}
void N20_Test_Stop(void){left_drive=right_drive=0;}
void N20_SetDrive(int8_t l,int8_t r){
 left_drive=l*AVOID_LEFT_POLARITY;right_drive=r*AVOID_RIGHT_POLARITY;
 assert(left_drive>=0&&left_drive<=25&&right_drive>=0&&right_drive<=25);
}
static void Step(int l,int r){
 htim3.cnt=(uint16_t)(htim3.cnt-l);
 htim4.cnt=(uint16_t)(htim4.cnt+r);
 tick+=10;StraightTest_WatchdogTick();StraightTest_Task();
}
static void Init(void){
 htim3.cnt=3;htim4.cnt=65530;mock_gpio_b.BSRR=0;
 StraightTest_Init();assert(straight_test.ready);
 assert(straight_test.state==STRAIGHT_CALIBRATING && !left_drive && !right_drive);
}
static void Start(void){
 for(int i=0;i<710 && straight_test.state!=STRAIGHT_RUNNING;++i) {
  assert(!left_drive);
  Step(0,0);
 }
 assert(straight_test.state==STRAIGHT_RUNNING);
 assert(straight_test.calibration_samples==200);
 assert(fabsf(straight_test.gyro_bias_dps-0.5f)<0.0001f);
}
static void Near(float a,float b,float tolerance){assert(fabsf(a-b)<tolerance);}
int main(void){
 Odometry o;
 assert(!Odometry_Reset(NULL,0,0));
 assert(Odometry_Reset(&o,10,65530));
 Odometry_Update(&o,(uint16_t)(10-(int)lroundf(ROBOT_LEFT_COUNTS_PER_WHEEL_REV)),(uint16_t)(65530+(int)lroundf(ROBOT_RIGHT_COUNTS_PER_WHEEL_REV)));
 Near(o.left_mm,ROBOT_WHEEL_CIRCUMFERENCE_MM,0.1f);
 Near(o.right_mm,ROBOT_WHEEL_CIRCUMFERENCE_MM,0.1f);
 Near(o.heading_rad,0,0.001f);
 Near(o.x_mm,ROBOT_WHEEL_CIRCUMFERENCE_MM,0.1f);
 Odometry_Update(&o,10,65530);
 Near(o.x_mm,0,0.001f);Near(o.y_mm,0,0.001f);
 Odometry_Reset(&o,0,0);
 Odometry_Update(&o,0,(uint16_t)lroundf(ROBOT_RIGHT_COUNTS_PER_WHEEL_REV));
 float radius=ROBOT_TRACK_WIDTH_MM/2;
 float angle=ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_TRACK_WIDTH_MM;
 Near(o.x_mm,radius*sinf(angle),0.1f);
 Near(o.y_mm,radius*(1-cosf(angle)),0.1f);
 Init();for(int i=0;i<100;++i)Step(0,0);assert(!left_drive);
 Start();assert(left_drive>0);
 for(int i=0;i<200 && straight_test.state==STRAIGHT_RUNNING;++i)Step(10,10);
 assert(straight_test.state==STRAIGHT_SETTLING && !left_drive);
 assert(straight_test.distance_mm>=200 && straight_test.distance_mm<202);
 for(int i=0;i<50;++i)Step(0,0);
 assert(straight_test.state==STRAIGHT_DONE);
 Init();Start();Step(60,20);assert(left_drive<right_drive);
 straight_test.command=2;Step(0,0);
 assert(straight_test.state==STRAIGHT_CANCELLED&&!left_drive);
 Init();straight_test.target_mm=NAN;
 for(int i=0;i<710;++i)Step(0,0);
 assert(straight_test.error==STRAIGHT_BAD_TARGET&&!left_drive);
 Init();Start();Step(-30,0);
 assert(straight_test.error==STRAIGHT_REVERSED&&!left_drive);
 Init();Start();Step(200,0);
 assert((straight_test.error==STRAIGHT_SKEW||straight_test.error==STRAIGHT_HEADING_ERROR)&&!left_drive);
 Init();Start();for(int i=0;i<70;++i)Step(0,0);
 assert(straight_test.error==STRAIGHT_STALL&&!left_drive);
 Init();Start();tick+=100;StraightTest_WatchdogTick();
 assert(mock_gpio_b.BSRR==(1U<<16));
 StraightTest_Task();assert(straight_test.error==STRAIGHT_LOOP_TIMEOUT&&!left_drive);
 Init();Start();
 for(int i=0;i<1001 && straight_test.state==STRAIGHT_RUNNING;++i)Step(1,1);
 assert(straight_test.error==STRAIGHT_TIMEOUT&&!left_drive);
 /* A completed trial must never restart automatically or on command=1. */
 Init();Start();
 for(int i=0;i<200 && straight_test.state==STRAIGHT_RUNNING;++i)Step(10,10);
 for(int i=0;i<1000;++i)Step(0,0);
 straight_test.command=1;Step(0,0);
 assert(straight_test.state==STRAIGHT_DONE&&!left_drive);
 Init();Step(10,0);assert(straight_test.error==STRAIGHT_NOT_STILL&&!left_drive);
 Init();straight_test.command=2;Step(0,0);
 for(int i=0;i<1000;++i)Step(0,0);
 assert(straight_test.state==STRAIGHT_CANCELLED&&!left_drive);
 Init();fail_imu=1;Step(0,0);assert(straight_test.error==STRAIGHT_IMU_ERROR);
 fail_imu=0;
 Init();Start();fail_imu=1;Step(0,0);
 assert(straight_test.error==STRAIGHT_IMU_ERROR&&!left_drive);fail_imu=0;
 Init();Start();mpu_test.gz_dps=20.5f;
 for(int i=0;i<10;++i)Step(10,10);
 assert(left_drive>right_drive); /* positive yaw corrected to the right */
 Init();mpu_test.az_g=-1;Start();mpu_test.gz_dps=20.5f;
 for(int i=0;i<10;++i)Step(10,10);
 assert(left_drive<right_drive); /* inverted mounting flips Z polarity */
 Init();for(int i=0;i<200;++i)Step(0,0);
 assert(straight_test.state==STRAIGHT_WAITING&&!left_drive);
 for(int i=0;i<499;++i)Step(0,0);
 assert(straight_test.state==STRAIGHT_WAITING&&!left_drive);
 Step(0,0);assert(straight_test.state==STRAIGHT_RUNNING);
 fail_init=1;StraightTest_Init();
 assert(!straight_test.ready && straight_test.error==STRAIGHT_INIT_ERROR);
 puts("odometry and straight trial: geometry, rollover, start/stop, correction, target and fault tests passed");
}
