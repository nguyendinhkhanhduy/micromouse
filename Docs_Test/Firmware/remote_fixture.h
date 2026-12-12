#pragma once
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "remote_control.h"
#include "robot_geometry.h"
#include "nav_run.h"
#include "nav_trace.h"
#include "motion_check.h"
#include "n20_test.h"
#include "vl53_test.h"
#include "mpu_test.h"
#include "avoid_test.h"
#include "motor_ident.h"

volatile MotionCheckState motion_check;
static int motion_enabled,motion_prepared,motion_trial;
void MotionCheck_Enable(uint8_t e){motion_enabled=e;}
void MotionCheck_Prepare(uint8_t t){++motion_prepared;motion_trial=t;}
void MotionCheck_Task(void){}
volatile NavRunState nav_run;
static int nav_enabled,nav_prepared,nav_fake_motion,nav_report_stops;
void NavRun_Enable(unsigned char e){nav_enabled=e;}
void NavRun_BootPlan(void){}
void NavRun_Prepare(void){++nav_prepared;}
void NavRun_SetObstacleMode(uint8_t e){nav_run.obstacle_mode=e;}
static uint32_t nav_limit_curve,nav_limit_accel;
void NavRun_SetLimits(uint32_t c,uint32_t a){nav_limit_curve=c;nav_limit_accel=a;}
static uint32_t nav_gain;static uint16_t nav_target;
void NavRun_Configure(const volatile uint32_t gains[6],uint16_t target){nav_gain=gains[0];nav_target=target;}
void NavRun_Task(void){if(nav_fake_motion)N20_SetDrive(-7,-7);}
void NavRun_TraceTask(void){}
void NavRun_ReportBegin(void){++nav_report_stops;}
void NavRun_ReportEnd(void){}
UART_HandleTypeDef huart1;
TIM_HandleTypeDef htim3,htim4;
static unsigned counter_reads;
static uint8_t interrupt_on_counter_read;
static void (*counter_read_hook)(void);
uint16_t Mock_ReadCounter(TIM_HandleTypeDef *timer){
 uint16_t value=timer->counter;++counter_reads;
 if(interrupt_on_counter_read){
  interrupt_on_counter_read=0;
  RemoteControl_WatchdogTick(); /* SysTick preempts a main-loop counter read. */
 }
 if(counter_read_hook){void (*h)(void)=counter_read_hook;counter_read_hook=0;h();}
 return value;
}
MockGPIO mock_gpio_b;
volatile N20_TestState n20_test;
volatile VL53_TestState vl53_test[4];
volatile MPU_TestState mpu_test;
static uint8_t *buffer;
static uint32_t tick;
static float l,r;
N20PWMReport N20_PWMReport(void){return (N20PWMReport){.period=800,.samples=400,
 .fractional=1,.average_left_u6=(uint32_t)(fabsf(l)*1000000),
 .average_right_u6=(uint32_t)(fabsf(r)*1000000)};}
static int block_report,cancel_read, raw_l, raw_r;
static float gyro_rate;
static HAL_StatusTypeDef gyro_status=HAL_OK;
static void Feed(char c);
uint32_t HAL_GetTick(void) { return tick; }
void HAL_NVIC_SetPriority(int irq,int a,int b) {(void)irq;(void)a;(void)b;}
void HAL_NVIC_EnableIRQ(int irq) {(void)irq;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {(void)u;assert(n==1);buffer=p;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) {(void)u;return HAL_OK;}
static uint8_t fail_motor_init;
void N20_Test_Init(void) {n20_test.ready=!fail_motor_init;}
void N20_Test_Stop(void) {l=r=0;mock_gpio_b.BSRR=GPIO_PIN_0<<16;}
static unsigned brakes;
void N20_Brake(void){l=r=0;++brakes;mock_gpio_b.BSRR=GPIO_PIN_0;}
void N20_SetDrive(int8_t a,int8_t b) {raw_l=a;raw_r=b;l=a*AVOID_LEFT_POLARITY;r=b*AVOID_RIGHT_POLARITY;mock_gpio_b.BSRR=GPIO_PIN_0;}
void N20_SetDriveFine(int16_t a,int16_t b) {l=a*AVOID_LEFT_POLARITY/10.0f;r=b*AVOID_RIGHT_POLARITY/10.0f;mock_gpio_b.BSRR=(a||b)?GPIO_PIN_0:GPIO_PIN_0<<16;}
void N20_SetDriveClosedLoop(float a,float b) {l=a*AVOID_LEFT_POLARITY;r=b*AVOID_RIGHT_POLARITY;mock_gpio_b.BSRR=(a!=0||b!=0)?GPIO_PIN_0:GPIO_PIN_0<<16;}
static unsigned hold_calls;
void N20_SetDriveClosedLoopHold(float a,float b){++hold_calls;N20_SetDriveClosedLoop(a,b);}
void VL53_Test_InitSelected(uint8_t mask) {assert(mask==15);for(int i=0;i<4;++i)vl53_test[i].ready=1;}
void MPU_Test_Init(void) {}
HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t timeout) {(void)timeout;mpu_test.valid=gyro_status==HAL_OK;mpu_test.gz_dps=gyro_rate;return gyro_status;}
void IR_Test_Init(void) {}
void IR_Test_Task(void) {}
void MPU_Test_Task(void) {assert(l==0&&r==0);}
void Telemetry_SendPwmRanges(void){}
void VL53_Test_ReadOne(uint8_t i) {assert(l==0&&r==0);vl53_test[i].valid=1;vl53_test[i].mm=200;if(cancel_read){cancel_read=0;Feed('S');}}
void Telemetry_SendPidFrame(void) {}
uint8_t Telemetry_NavigationNeedsConfig(void){return 1;}
void Telemetry_SendNavigationFrame(void){}
void Telemetry_RequestNavigationRoute(void){}
void Telemetry_RequestSurvey(void){}
uint8_t Telemetry_SendSurvey(void){return 0;}
void Telemetry_SendIdentFrame(void) {}
void Telemetry_SendFrame(void) {if(block_report){tick+=600;RemoteControl_WatchdogTick();}}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u);
static void Feed(char c) {*buffer=(uint8_t)c;HAL_UART_RxCpltCallback(&huart1);}
static void Tune(const char *p){while(*p)Feed(*p++);}
/* Integration plant: accelerate, then exponential coast under short brake. */
static float SimulatedTrialAtDistance(float cruise,float brake_seconds,char command){
 Feed('S');RemoteControl_Task();tick+=100;
 uint16_t base_left=htim3.counter,base_right=htim4.counter;
 unsigned initial_brakes=brakes;uint32_t brake_tick=0;
 float position=0,speed=0;
 Feed(command);RemoteControl_Task();
 for(unsigned i=0;i<70000;++i){
  if(brakes==initial_brakes)speed=fminf(cruise,speed+6);
  else speed*=expf(-.001f/brake_seconds);
  position+=speed*.001f;
  htim3.counter=(uint16_t)(base_left-(int32_t)floorf(position/(ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV)));
  htim4.counter=(uint16_t)(base_right+(int32_t)floorf(position/(ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV)));
  ++tick;if(i%100==0)Feed(command);RemoteControl_WatchdogTick();
  if(brakes>initial_brakes&&!brake_tick)brake_tick=tick;
  if(i%20==0)RemoteControl_Task();
  if(brake_tick&&tick-brake_tick>=320)break;
 }
 assert(remote_control.trial_state==2&&remote_control.trial_reason==9);
 return position;
}
static float SimulatedDistanceTrial(float cruise,float brake_seconds){return SimulatedTrialAtDistance(cruise,brake_seconds,'T');}
/* Synthetic bidirectional motor load with deadband and lag, not a fitted model of the operator's robot. */
static void SimulatedPidTurn(char command){
 RemoteControl_Init();gyro_rate=0;
 Tune("~101,200000,200000,0,200000,200000,0,30;");RemoteControl_Task();
 tick+=100;uint16_t base_l=htim3.counter,base_r=htim4.counter;
 float dl=0,dr=0,vl=0,vr=0,peak=0;Feed(command);RemoteControl_Task();
 assert(remote_control.pid_active&&l==0&&r==0&&!remote_control.manual_pwm);
 for(unsigned i=0;i<REMOTE_PID_TURN_MAX_MS&&remote_control.command==command;++i){
  float aim_l=copysignf(fmaxf(0,(fabsf(l)-8)*15),l);
  float aim_r=copysignf(fmaxf(0,(fabsf(r)-8.5f)*15),r);
  vl+=(aim_l-vl)*.001f/.08f;vr+=(aim_r-vr)*.001f/.08f;
  dl+=vl*.001f;dr+=vr*.001f;
  htim3.counter=(uint16_t)(base_l+(int32_t)lroundf(dl/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_LEFT_COUNTS_PER_WHEEL_REV)*ROBOT_LEFT_ENCODER_SIGN);
  htim4.counter=(uint16_t)(base_r+(int32_t)lroundf(dr/ROBOT_WHEEL_CIRCUMFERENCE_MM*ROBOT_RIGHT_COUNTS_PER_WHEEL_REV)*ROBOT_RIGHT_ENCODER_SIGN);
  gyro_rate=(vr-vl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI;
  ++tick;if(i%100==0)Feed(command);RemoteControl_WatchdogTick();
  if(i%10==0)RemoteControl_Task();
  peak=fmaxf(peak,fmaxf(fabsf(l),fabsf(r)));
  assert(!remote_control.pid_fault);
 }
 RemoteControl_Task();
 assert(remote_control.command=='S'&&!remote_control.pid_active&&l==0&&r==0);
 assert(remote_control.turn_result==1||remote_control.turn_result==2);
 assert(peak>4&&peak<=REMOTE_MAX_DUTY_PERCENT);
 assert(fabsf((dr-dl)/ROBOT_TRACK_WIDTH_MM*180/ROBOT_PI)>28);
 Feed(command);RemoteControl_Task();assert(remote_control.command=='S'&&l==0&&r==0);
 gyro_rate=0;Feed('S');RemoteControl_Task();
}
