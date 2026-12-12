#ifndef N20_TEST_H
#define N20_TEST_H
#include "main.h"
typedef struct {
    HAL_StatusTypeDef status;
    uint8_t ready, running, test_number, done;
    int32_t left_counts, right_counts;
    uint32_t completed;
} N20_TestState;
extern volatile N20_TestState n20_test;
void N20_Test_Init(void);
void N20_Test_Task(void);
void N20_Test_Stop(void);
typedef struct {
    uint16_t left_duty10,right_duty10; /* 0..1000 = 0..100%, debugger controls. */
    uint8_t ready;
    uint32_t left_high_ns,right_high_ns;
} N20_PWMProbeState;
extern volatile N20_PWMProbeState n20_pwm_probe;
/* Fixed hardware PWM for scope/meter checks; STBY and all IN pins stay LOW. */
void N20_PWMProbe_Init(void);
void N20_PWMProbe_Task(void);
/* Both bridge inputs HIGH: short brake, never reverse-drive the wheels. */
void N20_Brake(void);
/* Signed duty: positive=IN1 HIGH, negative=IN2 HIGH. Init must succeed first. */
void N20_SetDrive(int8_t motor_a_percent, int8_t motor_b_percent);
/* Fine PWM: +1 = +0.1%, -1 = -0.1%, +/-1000 = +/-100%. */
void N20_SetDriveFine(int16_t motor_a_tenths, int16_t motor_b_tenths);
/* PID-only fractional duty. Average duty is spread over 20 kHz PWM periods. */
void N20_SetDriveClosedLoop(float motor_a_percent,float motor_b_percent);
/* Keep an already-running bridge enabled at zero duty during a distance run. */
void N20_SetDriveClosedLoopHold(float motor_a_percent,float motor_b_percent);
void N20_PWMUpdateIRQ(void);
typedef struct {
    uint32_t period,compare_left,compare_right,average_left_u6,average_right_u6;
    uint32_t samples,ccmr1,ccmr2,ccer,cr1,bdtr;
    uint32_t gpio_modes,gpio_alts,gpio_levels,dir_levels;
    uint32_t clock_hz;
    uint32_t right_period,right_clock_hz,right_ccmr2,right_ccer,right_cr1;
    uint8_t fractional;
} N20PWMReport;
N20PWMReport N20_PWMReport(void);
/* Non-consuming view: identification owns the per-interval accumulator. */
N20PWMReport N20_PWMReportPeek(void);
#endif
