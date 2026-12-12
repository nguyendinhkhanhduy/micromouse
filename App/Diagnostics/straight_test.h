#ifndef STRAIGHT_TEST_H
#define STRAIGHT_TEST_H
#include <stdint.h>
typedef enum {
    STRAIGHT_IDLE, STRAIGHT_RUNNING, STRAIGHT_SETTLING,
    STRAIGHT_DONE, STRAIGHT_CANCELLED, STRAIGHT_FAULT,
    STRAIGHT_CALIBRATING, STRAIGHT_WAITING
} StraightState;
typedef enum {
    STRAIGHT_OK, STRAIGHT_INIT_ERROR, STRAIGHT_BAD_TARGET,
    STRAIGHT_REVERSED, STRAIGHT_SKEW, STRAIGHT_STALL,
    STRAIGHT_TIMEOUT, STRAIGHT_LOOP_TIMEOUT,
    STRAIGHT_IMU_ERROR, STRAIGHT_NOT_STILL, STRAIGHT_HEADING_ERROR
} StraightError;
typedef struct {
    StraightState state;
    StraightError error;
    uint8_t ready;
    uint8_t command; /* 2=cancel. Starts automatically ONCE after calibration + wait. */
    float target_mm; /* 50..300 mm; latched at start. Default 200 mm. */
    float left_mm, right_mm, distance_mm, x_mm, y_mm, heading_deg;
    uint16_t left_raw, right_raw;
    int8_t left_duty, right_duty;
    uint32_t elapsed_ms;
    uint16_t calibration_samples;
    uint32_t wait_remaining_ms;
    float gyro_bias_dps, gyro_heading_deg;
} StraightTest;
extern volatile StraightTest straight_test;
void StraightTest_Init(void);
void StraightTest_Task(void);
void StraightTest_WatchdogTick(void);
#endif