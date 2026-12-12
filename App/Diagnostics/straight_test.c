#include "straight_test.h"
#include "odometry.h"
#include "robot_geometry.h"
#include "n20_test.h"
#include "avoid_test.h"
#include "mpu_test.h"
#include <math.h>
extern TIM_HandleTypeDef htim3,htim4;
volatile StraightTest straight_test;
static Odometry odo;
static uint32_t last_step,started,settled,left_progress_tick,right_progress_tick;
static float target,left_progress,right_progress;
static volatile uint32_t heartbeat;
static volatile uint8_t drive_active,watchdog_fault;
static int8_t applied_left,applied_right;
static uint32_t phase_started,imu_tick;
static float bias_sum,bias_min,bias_max;
static float yaw_sign,previous_rate;
static uint8_t auto_pending;
static void Stop(void)
{
    drive_active=0;
    N20_Test_Stop();
    applied_left=applied_right=0;
    straight_test.left_duty=straight_test.right_duty=0;
}
static void Fault(StraightError error)
{
    Stop(); auto_pending=0; straight_test.error=error; straight_test.state=STRAIGHT_FAULT;
}
void StraightTest_WatchdogTick(void)
{
    if(drive_active && HAL_GetTick()-heartbeat>=100U) {
        GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
        drive_active=0; watchdog_fault=1;
    }
}
static void Sample(void)
{
    uint16_t l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    Odometry_Update(&odo,l,r);
    straight_test.left_raw=l; straight_test.right_raw=r;
    straight_test.left_mm=odo.left_mm; straight_test.right_mm=odo.right_mm;
    straight_test.distance_mm=(odo.left_mm+odo.right_mm)*0.5f;
    straight_test.x_mm=odo.x_mm; straight_test.y_mm=odo.y_mm;
    straight_test.heading_deg=odo.heading_rad*180.0f/ROBOT_PI;
}
void StraightTest_Init(void)
{
    drive_active=watchdog_fault=0; auto_pending=0;
    straight_test=(StraightTest){.target_mm=200.0f,.state=STRAIGHT_IDLE};
    N20_Test_Init();
    Stop(); /* Cancel the N20 six-step automatic sequence. */
    if(!n20_test.ready ||
       !Odometry_Reset(&odo,(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),
                            (uint16_t)__HAL_TIM_GET_COUNTER(&htim4))) {
        Fault(STRAIGHT_INIT_ERROR); return;
    }
    MPU_Test_Init();
    if(!mpu_test.ready) { Fault(STRAIGHT_IMU_ERROR); return; }
    Sample(); last_step=phase_started=HAL_GetTick();
    bias_sum=0; bias_min=1000; bias_max=-1000;
    previous_rate=0; yaw_sign=1;
    straight_test.ready=1;
    straight_test.state=STRAIGHT_CALIBRATING;
    auto_pending=1;
}
static int8_t Duty(float value)
{
    if(value<8) value=8;
    if(value>25) value=25;
    return (int8_t)(value+0.5f);
}
/* Require a stationary, approximately horizontal MPU board. */
static uint8_t Stationary(void)
{
    float ax=mpu_test.ax_g,ay=mpu_test.ay_g,az=mpu_test.az_g;
    float g2=ax*ax+ay*ay+az*az;
    return isfinite(g2) && g2>0.81f && g2<1.21f && fabsf(az)>0.85f &&
        fabsf(mpu_test.gx_dps)<5 && fabsf(mpu_test.gy_dps)<5 &&
        fabsf(mpu_test.gz_dps)<5 &&
        fabsf(odo.left_mm)<0.5f && fabsf(odo.right_mm)<0.5f;
}
static uint8_t ReadImu(void)
{
    if(MPU_Test_ReadNow(5U)!=HAL_OK || !mpu_test.valid ||
       !isfinite(mpu_test.gz_dps) || fabsf(mpu_test.gz_dps)>240) {
        Fault(STRAIGHT_IMU_ERROR); return 0;
    }
    if(watchdog_fault) {
        watchdog_fault=0; Fault(STRAIGHT_LOOP_TIMEOUT); return 0;
    }
    return 1;
}
void StraightTest_Task(void)
{
    uint32_t now=HAL_GetTick();
    if(!straight_test.ready) return;
    if(watchdog_fault) {
        watchdog_fault=0; straight_test.command=0;
        Fault(STRAIGHT_LOOP_TIMEOUT); return;
    }
    uint8_t cmd=straight_test.command;
    if(cmd==2) {
        straight_test.command=0; auto_pending=0; Stop(); Sample();
        straight_test.state=STRAIGHT_CANCELLED; return;
    }
    if(now-last_step<10U) return;
    last_step=now;
    Sample();
    if(straight_test.state==STRAIGHT_CALIBRATING ||
       straight_test.state==STRAIGHT_WAITING) {
        straight_test.command=0; /* Start commands cannot skip calibration. */
        if(!ReadImu()) return;
        now=HAL_GetTick();
        if(!Stationary()) { Fault(STRAIGHT_NOT_STILL); return; }
        if(straight_test.state==STRAIGHT_CALIBRATING) {
            if(now-phase_started>5000U) { Fault(STRAIGHT_IMU_ERROR); return; }
            float z=mpu_test.gz_dps;
            bias_sum+=z;
            if(z<bias_min) bias_min=z;
            if(z>bias_max) bias_max=z;
            ++straight_test.calibration_samples;
            if(straight_test.calibration_samples>=200U) {
                if(bias_max-bias_min>1.5f) { Fault(STRAIGHT_NOT_STILL); return; }
                straight_test.gyro_bias_dps=bias_sum/straight_test.calibration_samples;
                yaw_sign=mpu_test.az_g>=0 ? 1.0f : -1.0f;
                phase_started=now;
                straight_test.wait_remaining_ms=5000U;
                straight_test.state=STRAIGHT_WAITING;
            }
            return;
        }
        if(fabsf(mpu_test.gz_dps-straight_test.gyro_bias_dps)>1.5f) {
            Fault(STRAIGHT_NOT_STILL); return;
        }
        uint32_t elapsed=now-phase_started;
        straight_test.wait_remaining_ms=elapsed<5000U ? 5000U-elapsed : 0;
        if(elapsed<5000U) return;
        if(!auto_pending) return;
        auto_pending=0;
        cmd=1;
    } else if(cmd==1) {
        /* One trial per power/reset. Manual start cannot rearm a finished run. */
        straight_test.command=0;
        cmd=0;
    }
    if(cmd==1) {
        straight_test.command=0;
        if(straight_test.state==STRAIGHT_RUNNING ||
           straight_test.state==STRAIGHT_SETTLING) return;
        Stop(); target=straight_test.target_mm;
        if(!isfinite(target)||target<50||target>300) { Fault(STRAIGHT_BAD_TARGET); return; }
        Odometry_Reset(&odo,straight_test.left_raw,straight_test.right_raw);
        Sample();
        started=left_progress_tick=right_progress_tick=now;
        left_progress=right_progress=0;
        straight_test.elapsed_ms=0; straight_test.error=STRAIGHT_OK;
        straight_test.gyro_heading_deg=0;
        imu_tick=now;
        previous_rate=(mpu_test.gz_dps-straight_test.gyro_bias_dps)*yaw_sign;
        straight_test.state=STRAIGHT_RUNNING;
    }
    if(straight_test.state==STRAIGHT_SETTLING) {
        if(now-settled>=500U) straight_test.state=STRAIGHT_DONE;
        return;
    }
    if(straight_test.state!=STRAIGHT_RUNNING) return;
    if(!ReadImu()) return;
    now=HAL_GetTick();
    uint32_t dt=now-imu_tick;
    if(dt>50U) { Fault(STRAIGHT_IMU_ERROR); return; }
    float rate=(mpu_test.gz_dps-straight_test.gyro_bias_dps)*yaw_sign;
    straight_test.gyro_heading_deg+=(previous_rate+rate)*0.5f*(dt/1000.0f);
    imu_tick=now; previous_rate=rate;
    if(fabsf(straight_test.gyro_heading_deg)>20.0f ||
       fabsf(straight_test.gyro_heading_deg-straight_test.heading_deg)>15.0f) {
        Fault(STRAIGHT_HEADING_ERROR); return;
    }
    straight_test.elapsed_ms=now-started;
    if(now-started>=10000U) { Fault(STRAIGHT_TIMEOUT); return; }
    if(odo.left_mm < -3 || odo.right_mm < -3) { Fault(STRAIGHT_REVERSED); return; }
    if(fabsf(odo.left_mm-odo.right_mm)>20) { Fault(STRAIGHT_SKEW); return; }
    float distance=(odo.left_mm+odo.right_mm)*0.5f;
    if(distance>=target) {
        Stop(); settled=now; straight_test.state=STRAIGHT_SETTLING; return;
    }
    if(odo.left_mm-left_progress>=1) { left_progress=odo.left_mm; left_progress_tick=now; }
    if(odo.right_mm-right_progress>=1) { right_progress=odo.right_mm; right_progress_tick=now; }
    if(now-left_progress_tick>=700U || now-right_progress_tick>=700U) {
        Fault(STRAIGHT_STALL); return;
    }
    /* Low-duty distance trial, not a calibrated velocity controller. */
    float remaining=target-distance;
    float base=remaining>=60 ? 20 : 12+remaining*(8.0f/60.0f);
    /* Positive yaw means left turn: speed up left, slow down right. */
    float correction=(odo.left_mm-odo.right_mm)*0.25f
                     -straight_test.gyro_heading_deg*0.6f;
    if(correction>5) correction=5;
    if(correction< -5) correction=-5;
    int8_t l=Duty(base-correction),r=Duty(base+correction);
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if(!watchdog_fault) {
        heartbeat=now;
        if(l!=applied_left || r!=applied_right) {
            N20_SetDrive((int8_t)(l*AVOID_LEFT_POLARITY),(int8_t)(r*AVOID_RIGHT_POLARITY));
            applied_left=l; applied_right=r;
        }
        straight_test.left_duty=l; straight_test.right_duty=r;
        drive_active=1;
    }
    __set_PRIMASK(irq);
}