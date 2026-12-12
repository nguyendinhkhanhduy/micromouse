#include "telemetry_test.h"
#include "vl53_test.h"
#include "mpu_test.h"
#include "ir_test.h"
#include <stdio.h>
#include <math.h>
#include "remote_control.h"
#include "nav_run.h"
#include "motion_check.h"
#include "imu_check.h"
#include "hardware_test.h"
#include "avoid_test.h"
#include "motor_ident.h"
#include "robot_geometry.h"
#include "n20_test.h"
#include "nav_trace.h"

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
volatile uint32_t telemetry_tx_errors;
volatile HAL_StatusTypeDef telemetry_encoder_status;
static uint32_t last_send, sequence;
#include "telemetry_private.h"

void Telemetry_Test_Init(void)
{
    /* Read-only monitoring: the motor driver remains disabled. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    telemetry_tx_errors = sequence = 0;
    telemetry_encoder_status = HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_StatusTypeDef right = HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    if (right != HAL_OK) telemetry_encoder_status = right;
    VL53_Test_Init();
    MPU_Test_Init();
    IR_Test_Init();
    last_send = HAL_GetTick();
}

static long Duty(uint32_t compare, uint64_t period, uint16_t in1, uint16_t in2)
{
    int sign = HAL_GPIO_ReadPin(GPIOA,in1)==GPIO_PIN_SET ? 1 :
               HAL_GPIO_ReadPin(GPIOA,in2)==GPIO_PIN_SET ? -1 : 0;
    return (long)((uint64_t)compare * 100U / period) * sign;
}

void Telemetry_Test_Task(void)
{
    VL53_Test_Task();
    MPU_Test_Task();
    IR_Test_Task();
    uint32_t now = HAL_GetTick();
    if (now - last_send < 750U) return;
    last_send = now;
    Telemetry_SendFrame();
}

void Telemetry_SendFrame(void)
{
    if(NavTrace_Info()->state==2&&TraceAtRest())return; /* Prioritize frozen log upload at rest. */
    uint32_t now = HAL_GetTick();
    /* Integers avoid requiring newlib printf floating-point support. */
#if HARDWARE_TEST_MODE == HW_TEST_IMU_CHECK || HARDWARE_TEST_MODE == HW_TEST_REMOTE
    /* The static buffer stays untouched until HAL finishes interrupt TX. */
    if(huart1.gState!=HAL_UART_STATE_READY)return;
    static char line[896];
#else
    char line[896];
#endif
    int n = snprintf(line, sizeof(line),
        "{\"v\":1,\"seq\":%lu,\"ms\":%lu,"
        "\"vl\":[[%u,%u,%u,%ld,%u],[%u,%u,%u,%ld,%u],[%u,%u,%u,%ld,%u],[%u,%u,%u,%ld,%u]],"
        "\"imu\":[%u,%d,%d,%d,%d,%d,%d,%d],\"ir\":[%u,%u,%u,%u],"
        "\"enc\":[%lu,%lu],\"motor\":[%ld,%ld,%u],\"status\":[%u,%u,%lu,%u],\"ctrl\":[%u,%lu,%u],\"nav\":[%u,%u,%ld,%ld,%ld,%u,%u,%lu],\"imu_diag\":[%u,%u,%lu,%lu,%u],\"mpu_check\":[%u,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%ld],\"cal_diag\":[%u,%lu,%ld],\"turn_diag\":[%ld,%ld,%lu,%lu],\"angle_diag\":[%u,%lu],\"gyro_cfg\":[%u,%u,%u],\"nav_cal\":[%u,%u,%ld],\"encoder_diag\":[%u,%ld,%ld,%ld,%ld,%lu,%d,%d],\"motion_check\":[%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld]}\r\n",
        (unsigned long)++sequence, (unsigned long)now,
        (unsigned)vl53_test[0].ready, (unsigned)vl53_test[0].valid,
        (unsigned)vl53_test[0].mm, (long)vl53_test[0].init_status, (unsigned)vl53_test[0].range_status,
        (unsigned)vl53_test[1].ready, (unsigned)vl53_test[1].valid,
        (unsigned)vl53_test[1].mm, (long)vl53_test[1].init_status, (unsigned)vl53_test[1].range_status,
        (unsigned)vl53_test[2].ready, (unsigned)vl53_test[2].valid,
        (unsigned)vl53_test[2].mm, (long)vl53_test[2].init_status, (unsigned)vl53_test[2].range_status,
        (unsigned)vl53_test[3].ready, (unsigned)vl53_test[3].valid,
        (unsigned)vl53_test[3].mm, (long)vl53_test[3].init_status, (unsigned)vl53_test[3].range_status,
        (unsigned)mpu_test.valid, (int)mpu_test.ax, (int)mpu_test.ay, (int)mpu_test.az,
        (int)mpu_test.gx, (int)mpu_test.gy, (int)mpu_test.gz, (int)mpu_test.temperature_raw,
        (unsigned)ir_test.left_raw, (unsigned)ir_test.right_raw,
        (unsigned)ir_test.left_detected, (unsigned)ir_test.right_detected,
        (unsigned long)__HAL_TIM_GET_COUNTER(&htim3), (unsigned long)__HAL_TIM_GET_COUNTER(&htim4),
        Duty(htim1.Instance->CCR1, (uint64_t)__HAL_TIM_GET_AUTORELOAD(&htim1)+1U, GPIO_PIN_0, GPIO_PIN_1),
        Duty(htim2.Instance->CCR3, (uint64_t)__HAL_TIM_GET_AUTORELOAD(&htim2)+1U, GPIO_PIN_2, GPIO_PIN_3),
        (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0),
        (unsigned)mpu_test.ready, (unsigned)mpu_test.status,
        (unsigned long)telemetry_tx_errors, (unsigned)telemetry_encoder_status,
        (unsigned)remote_control.mode,(unsigned long)remote_control.received,
        (unsigned)(remote_control.mode==3 ? motion_check.error : remote_control.mode==2 ? nav_run.error : remote_control.mode ? avoid_test.error : 0),
        (unsigned)nav_run.phase,(unsigned)nav_run.error,
        (long)nav_run.pose.x_mm,(long)nav_run.pose.y_mm,
        (long)(nav_run.pose.yaw_rad*572.957795f),
        (unsigned)nav_run.waypoint,(unsigned)nav_run.length,(unsigned long)nav_run.travel_mm,
        (unsigned)nav_run.imu_reason,(unsigned)nav_run.imu_hal_status,
        (unsigned long)nav_run.imu_i2c_error,(unsigned long)nav_run.imu_read_ms,(unsigned)nav_run.imu_retries,
        (unsigned)(HARDWARE_TEST_MODE==HW_TEST_IMU_CHECK),(unsigned)imu_check.phase,
        (unsigned)mpu_test.config_ok,(unsigned)imu_check.samples,(unsigned long)imu_check.errors,
        (long)(imu_check.bias_x*1000),(long)(imu_check.bias_y*1000),(long)(imu_check.bias_z*1000),
        (long)(imu_check.noise_z_dps*1000),(long)(imu_check.max_abs_z_dps*10),
        (long)(imu_check.corrected_z_dps*10),(unsigned long)imu_check.saturated,
        (unsigned long)imu_check.max_read_ms,(long)(imu_check.yaw_deg*10),
        (unsigned)imu_check.reject_reason,(unsigned long)imu_check.rejected,(long)(imu_check.accel_norm_g*1000),
        (long)(imu_check.min_z_dps*10),(long)(imu_check.max_z_dps*10),
        (unsigned long)imu_check.positive_samples,(unsigned long)imu_check.negative_samples,
        (unsigned)imu_check.yaw_valid,(unsigned long)imu_check.yaw_gaps,
        1000U,(unsigned)(MPU_GYRO_LSB_PER_DPS*1000),(unsigned)MPU_GYRO_CLIP_DPS,
        (unsigned)nav_run.calibration_samples,(unsigned)nav_run.calibration_rejected,(long)(nav_run.gyro_noise_dps*1000),
        (unsigned)nav_run.encoder_reason,(long)(nav_run.step_left_mm*1000),(long)(nav_run.step_right_mm*1000),
        (long)(nav_run.step_encoder_rad*57295.7795f),(long)(nav_run.step_gyro_rad*57295.7795f),
        (unsigned long)nav_run.step_ms,(int)nav_run.fault_left_duty,(int)nav_run.fault_right_duty,
        (unsigned)motion_check.phase,(unsigned)motion_check.trial,(unsigned)motion_check.error,(unsigned)motion_check.result,
        (long)motion_check.raw_left,(long)motion_check.raw_right,(long)(motion_check.left_mm*1000),(long)(motion_check.right_mm*1000),
        (long)(motion_check.encoder_deg*1000),(long)(motion_check.gyro_deg*1000),(long)(motion_check.peak_dps*10));
    if (n <= 0 || (size_t)n >= sizeof(line)) { ++telemetry_tx_errors; return; }
#if HARDWARE_TEST_MODE == HW_TEST_IMU_CHECK || HARDWARE_TEST_MODE == HW_TEST_REMOTE
    if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)line,(uint16_t)n)!=HAL_OK)++telemetry_tx_errors;
#else
    if(HAL_UART_Transmit(&huart1,(uint8_t*)line,(uint16_t)n,700)!=HAL_OK)++telemetry_tx_errors;
#endif
}
