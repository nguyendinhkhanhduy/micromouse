#include "nav_run.h"
#include "n20_test.h"
#include "mpu_test.h"
#include "vl53_test.h"
#include "robot_geometry.h"
#include "nav_trace.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
TIM_HandleTypeDef htim3,htim4;MockGPIO mock_gpio_b;
volatile N20_TestState n20_test;
volatile MPU_TestState mpu_test;
volatile VL53_TestState vl53_test[4];
static uint32_t tick;static float left,right;static int fail_imu,close_obstacle,cancel_range,retry_stopped;
static unsigned range_reads;static int invalid_range,move_during_range;
static uint16_t range_override[4];
static unsigned transient_ranges;static uint8_t bad_sensor,bad_range_status=2;
static int range_api_error;
static int active_shot_mock=-1;
int VL53_ActiveShot(void){return active_shot_mock;}
uint32_t HAL_GetTick(void){return tick;}
void N20_Test_Stop(void){left=right=0;mock_gpio_b.BSRR=GPIO_PIN_0<<16;}
void N20_SetDrive(int8_t l,int8_t r){left=l;right=r;mock_gpio_b.BSRR=GPIO_PIN_0;}
void N20_SetDriveClosedLoopHold(float l,float r){left=l;right=r;mock_gpio_b.BSRR=GPIO_PIN_0;}
HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t t){assert(t==10);if(retry_stopped){assert(!left&&!right);retry_stopped=0;}if(fail_imu==2){fail_imu=0;retry_stopped=1;return HAL_ERROR;}return fail_imu?HAL_ERROR:HAL_OK;}
void VL53_Test_ReadOne(uint8_t i){
 assert(!left&&!right);++range_reads;
 int bad=i==bad_sensor&&(invalid_range||transient_ranges||range_api_error);
 if(i==bad_sensor&&transient_ranges)--transient_ranges;
 vl53_test[i].valid=!bad;vl53_test[i].api_status=bad?range_api_error:0;
 vl53_test[i].range_status=bad?bad_range_status:0;
 if(!bad)vl53_test[i].mm=range_override[i]?range_override[i]:close_obstacle?50:500;
 if(move_during_range)htim4.cnt+=20;
 if(cancel_range)NavRun_Enable(0);
}
static void Setup(void){
 tick=0;fail_imu=close_obstacle=cancel_range=retry_stopped=invalid_range=move_during_range=0;range_reads=0;htim3.cnt=htim4.cnt=0;
 NavRun_SetObstacleMode(0);
 NavRun_SetRandomSpots(0); /* these tests check the generic one-block pipeline */
 transient_ranges=bad_sensor=range_api_error=0;bad_range_status=2;
 for(unsigned i=0;i<4;++i)range_override[i]=0;
 n20_test.ready=1;mpu_test=(MPU_TestState){.ready=1,.valid=1,.az_g=1};
 const uint32_t defaults[6]={80000,200000,0,80000,200000,0};NavRun_Configure(defaults,30);
 vl53_test[1].ready=vl53_test[2].ready=1;
 NavRun_BootPlan();NavRun_Prepare();assert(nav_run.ready&&nav_run.length>40&&!left&&!right);NavRun_Enable(1);
}
static int keep_start_heading; /* 1: keep +Y so the opening pivot is exercised. */
static void Calibrate(void){uint32_t cal_t0=tick;for(int i=0;i<600&&nav_run.phase==NAV_RUN_CALIBRATING;++i){tick+=NAV_RUN_CAL_PERIOD_MS;NavRun_Task();assert(!left&&!right);}assert(nav_run.phase==NAV_RUN_TRACKING);
 /* 200 samples at the 10 ms MPU rate: about 1 s settle + 2 s, not 1 s + 4 s. */
 assert(nav_run.calibration_samples==200&&tick-cal_t0<=3400);if(!keep_start_heading)nav_run.pose.yaw_rad=PathFollow_Curve(NULL)[0].heading_rad;}
static void Step(void){tick+=20;NavRun_Task();}
static void StartMotion(void){for(int i=0;i<12&&!left&&!right;++i)Step();assert(left||right);}
int main(void){
 Setup();tick+=5000;NavRun_Prepare();assert(nav_run.ready);NavRun_Enable(1);Calibrate();StartMotion();
 tick+=100;NavRun_WatchdogTick();assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));NavRun_Task();assert(nav_run.error==NAV_RUN_LOOP_TIMEOUT&&!left&&!right);
 Setup();mpu_test.gz_dps=10;for(int i=0;i<1100;++i)Step();assert(nav_run.phase==NAV_RUN_CALIBRATING&&nav_run.error==NAV_RUN_OK&&!left&&!right);
 Setup();Calibrate();fail_imu=1;Step();assert(nav_run.error==NAV_RUN_IMU_ERROR&&!left&&!right);
 Setup();Calibrate();close_obstacle=1;Step();
 StartMotion();assert(nav_run.error==NAV_RUN_OK);
 Setup();vl53_test[1].ready=vl53_test[2].ready=0;NavRun_Prepare();NavRun_Enable(1);assert(nav_run.ready);Calibrate();StartMotion();
 Setup();Calibrate();Step();Step();NavRun_Enable(0);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 Setup();Calibrate();for(int i=0;i<155;++i)Step();assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK&&(nav_run.warning_flags&64));
 Setup();Calibrate();nav_run.travel_mm=200;Step();assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.error==NAV_RUN_OK);
 Setup();Calibrate();StartMotion();htim3.cnt=10000;Step();assert(nav_run.error==NAV_RUN_ENCODER_ERROR&&nav_run.encoder_reason==1&&!left&&!right);
 assert(nav_run.stop_diagnostics[0]==NAV_RUN_ENCODER_ERROR&&nav_run.stop_diagnostics[1]>0&&nav_run.stop_diagnostics[2]>0);
 assert(nav_run.stop_diagnostics[5]>0&&nav_run.stop_diagnostics[6]>0&&nav_run.left_pwm_percent==0&&nav_run.right_pwm_percent==0);
 Setup();NavRun_Task();assert(!left&&!right);NavRun_Enable(0);
 Setup();Calibrate();StartMotion();
 fail_imu=2;--htim3.cnt;++htim4.cnt;Step();
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.imu_retries==1&&!left&&!right&&nav_run.travel_mm>0);
 StartMotion();
 Setup();Calibrate();mpu_test.gz_dps=245;Step();assert(nav_run.error==NAV_RUN_IMU_ERROR&&nav_run.imu_reason==5&&!left&&!right);
 Setup();Calibrate();Step();Step();
 for(int i=0;i<3;++i){fail_imu=2;Step();assert(nav_run.imu_retries==i+1&&nav_run.phase==NAV_RUN_TRACKING&&!left&&!right);Step();}
 fail_imu=2;Step();assert(nav_run.error==NAV_RUN_IMU_ERROR&&nav_run.imu_reason==2&&!left&&!right);
 Setup();Calibrate();
 Step();Step();assert(fabsf(left)<=8.0001f&&fabsf(right)<=8.0001f); /* Two bounded ramp ticks, no fixed kick. */
 StartMotion();assert(left<=0&&right<=0);assert(left>=-8&&right>=-8);
 mpu_test.gz_dps=90;Step();assert(nav_run.left_target>nav_run.right_target&&nav_run.right_target>0&&nav_run.phase==NAV_RUN_TRACKING&&(left||right));
 mpu_test.gz_dps=0;StartMotion();assert(left<=0&&right<=0);
 Setup();for(int i=0;i<50;++i)Step();assert(nav_run.calibration_samples==1&&!left&&!right);
 mpu_test.gz_dps=10;Step();assert(nav_run.phase==NAV_RUN_CALIBRATING&&nav_run.calibration_samples==0&&nav_run.calibration_rejected==1);
 mpu_test.gz_dps=-.35f;Calibrate();assert(fabsf(nav_run.gyro_bias_dps+.35f)<.001f&&nav_run.gyro_noise_dps<.001f);
 Setup();htim3.cnt=100;Step();assert(nav_run.phase==NAV_RUN_CALIBRATING&&nav_run.error==NAV_RUN_OK&&!left&&!right);
 Setup();Calibrate();Step();Step(); /* Seed angle integration after optional range-read pause. */
 mpu_test.gz_dps=-200;htim3.cnt+=30;htim4.cnt+=30;Step();
 htim3.cnt+=30;htim4.cnt+=30;Step();
 assert(nav_run.error==NAV_RUN_ENCODER_ERROR&&nav_run.encoder_reason==3&&!left&&!right);
 assert(nav_run.step_encoder_rad>0&&nav_run.step_gyro_rad<0);
 /* Unequal encoder counts with a still gyro must not rotate the pose. */
 Setup();Calibrate();Step();float yaw_before=nav_run.pose.yaw_rad;htim4.cnt+=20;Step();
 assert(nav_run.error==NAV_RUN_OK&&fabsf(nav_run.step_encoder_rad)>.02f&&fabsf(nav_run.pose.yaw_rad-yaw_before)<1e-6f);
 Setup();Calibrate();htim3.cnt+=60;htim4.cnt+=60;Step();
 assert(nav_run.error==NAV_RUN_ENCODER_ERROR&&nav_run.encoder_reason==4&&!left&&!right);
 Setup();Calibrate();Step();StartMotion();
 FollowPose before=nav_run.pose;uint16_t samples=nav_run.calibration_samples;
 const uint32_t changed[6]={1000000,300000,1000,0,0,0};
 NavRun_Configure(changed,60);Step();
 assert(nav_run.target_mm_s==60&&nav_run.pid_gains[0]==1000000&&nav_run.pid_gains[2]==1000);
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.calibration_samples==samples);
 assert(nav_run.pose.x_mm==before.x_mm&&nav_run.pose.y_mm==before.y_mm);
 assert(left<0&&right==0&&nav_run.left_target>0);
 NavRun_Configure(changed,300);assert(nav_run.target_mm_s==300);
 NavRun_Configure(changed,700);assert(nav_run.target_mm_s==700);
 NavRun_Configure(changed,9);assert(nav_run.target_mm_s==700);
 const uint32_t invalid[6]={2000001,0,0,0,0,0};NavRun_Configure(invalid,30);assert(nav_run.pid_gains[0]==1000000);
 Setup();Calibrate();StartMotion();for(unsigned i=0;i<40;++i)Step();
 nav_run.pose.yaw_rad=PathFollow_Curve(NULL)[0].heading_rad;Step();
 assert(nav_run.left_target>0&&nav_run.right_target>0);
 assert(nav_run.left_pwm_percent>0&&nav_run.left_pwm_percent<=NAV_RUN_MAX_DUTY_PERCENT);
 assert(nav_run.right_pwm_percent>0&&nav_run.right_pwm_percent<=NAV_RUN_MAX_DUTY_PERCENT);
 Setup();Calibrate();StartMotion();float last_ref=nav_run.left_target;
 float heading=PathFollow_Curve(NULL)[0].heading_rad;
 nav_run.pose.x_mm-=6*sinf(heading);nav_run.pose.y_mm+=6*cosf(heading);Step();
 assert(nav_run.error==NAV_RUN_TRACK_ERROR&&nav_run.follow_reason==3&&!left&&!right);
 assert(nav_run.stop_diagnostics[1]==(int32_t)lroundf(last_ref*10));
 puts("PASS: A* live wheel PID gains and cruise target apply without restarting calibration/pose; zero-gain wheel stays off; bad config rejected.");
 {
  /* Ideal reference-following plant. */
  keep_start_heading=1;Setup();Calibrate();uint32_t began=tick;
  for(int i=0;i<3;++i)Step();assert(nav_run.left_target<0&&nav_run.right_target>0); /* Pivot left first. */float lm=0,rm=0;
  for(unsigned i=0;i<50000&&nav_run.phase==NAV_RUN_TRACKING;++i){
   float vl=nav_run.left_target,vr=nav_run.right_target;
   lm+=vl*.02f;rm+=vr*.02f;
   htim3.cnt=(uint16_t)(int32_t)lroundf(lm*ROBOT_LEFT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_ENCODER_SIGN);
   htim4.cnt=(uint16_t)(int32_t)lroundf(rm*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_ENCODER_SIGN);
   mpu_test.gz_dps=(vr-vl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;Step();
  }
  assert(nav_run.phase==NAV_RUN_DONE&&nav_run.error==NAV_RUN_OK&&!left&&!right);
  assert(nav_run.travel_mm>200&&tick-began>30000);
  assert(hypotf(nav_run.pose.x_mm-NAV_GOAL_X_MM,nav_run.pose.y_mm-NAV_GOAL_Y_MM)<3);
  const NavTraceInfo *record=NavTrace_Info();assert(record->state==2&&record->reason==1&&record->count>100&&record->count<=NAV_TRACE_CAPACITY);
  int32_t trace_row[NAV_TRACE_COLUMNS];assert(NavTrace_Row(0,trace_row)&&trace_row[2]==-600);
  assert(NavTrace_Row(record->count-1,trace_row)&&trace_row[0]>30000);
  printf("PASS: full-route reference simulation reaches goal after %.1f mm / %.1f s; no 20 cm or 30-second trial stop.\n",nav_run.travel_mm,(tick-began)/1000.0f);
 }
 puts("PASS: navigation calibration, soft no-progress warning, IMU/obstacle/encoder faults, explicit stop and independent watchdog.");
 return 0;
}
