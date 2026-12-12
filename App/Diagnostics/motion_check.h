#ifndef MOTION_CHECK_H
#define MOTION_CHECK_H
#include <stdint.h>
typedef struct {
 uint8_t phase,trial,error,result; /* phase:0idle,1cal,2pulse,3coast,4done,5fault */
 uint16_t calibration_samples;uint32_t elapsed_ms;
 int32_t raw_left,raw_right;
 float left_mm,right_mm,encoder_deg,gyro_deg,bias_dps,peak_dps;
 int8_t left_pwm,right_pwm;
} MotionCheckState;
extern volatile MotionCheckState motion_check;
/* trial0=forward10%,1=left8%,2=right8%; no automatic retry or correction. */
void MotionCheck_Prepare(uint8_t trial);
void MotionCheck_Enable(uint8_t enable);
void MotionCheck_Task(void);
void MotionCheck_WatchdogTick(void);
#endif