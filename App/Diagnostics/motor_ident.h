#ifndef MOTOR_IDENT_H
#define MOTOR_IDENT_H
#include <stdint.h>
#define MOTOR_IDENT_SAMPLES 200U
/* pwm_u6 retains its legacy field name; it now holds the LEFT interval duty. */
typedef struct { uint16_t dt_ms; int16_t left_delta,right_delta; int32_t pwm_u6,right_pwm_u6; } MotorIdentSample;
typedef struct {
 uint32_t id;
 uint16_t count,tx_index;
 uint16_t speed_warnings;
 uint8_t state,reason,requested,latched; /* 0idle,1capture,2upload,3complete */
 uint8_t speed_test;
 float min_mm_s[2],max_mm_s[2];
 int32_t min_pwm_u6[2];
} MotorIdentState;
extern volatile MotorIdentState motor_ident;
extern MotorIdentSample motor_ident_samples[MOTOR_IDENT_SAMPLES];
/* Fault-time PWM snapshot, retained after the driver is stopped. */
extern int32_t motor_ident_diag[15];
void MotorIdent_Init(void);
uint8_t MotorIdent_Request(void);
uint8_t MotorIdent_RequestSpeedTest(void);
void MotorIdent_SpeedReport(int32_t values[12]);
void MotorIdent_Stop(uint8_t reason);
void MotorIdent_Rearm(void);
void MotorIdent_Task(void);
void MotorIdent_WatchdogTick(void);
#endif
