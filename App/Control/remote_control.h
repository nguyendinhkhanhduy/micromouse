#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include "main.h"
#define REMOTE_TIMEOUT_MS 500U
#define REMOTE_MAX_DUTY_PERCENT 20U
#define REMOTE_DIRECT_MAX_DUTY_PERCENT 50U
#define REMOTE_STARTUP_TIMEOUT_MS 3500U
#define REMOTE_PROGRESS_TIMEOUT_MS 700U
#define REMOTE_TURN_DEGREES 30.0f
#define REMOTE_PID_TURN_MAX_MS 8000U
#define REMOTE_DIRECT_TURN_MAX_MS 3500U
#define REMOTE_GAIN_SCALE 1000000U
typedef struct {
    uint8_t ready, command, duty, timed_out;
    uint8_t manual_pwm; /* E/D forward/reverse, A/C left/right direct power. */
    uint8_t mode; /* 0=manual, 1=local obstacle avoidance, 2=A* full route, 3=motion diagnostic */
    uint32_t received, errors;
    float turn_deg, encoder_turn_deg, straight_skew_mm;
    uint8_t turn_command,turn_result; /* L/R; 0running,1gyro,2encoder,3timeout,4stale,5feedback,6cancel. */
    float turn_target_mm_s; /* Wheel speed magnitude during a PID turn. */
    int8_t left_pwm, right_pwm; /* Logical wheel PWM before polarity. */
    int16_t left_pwm10, right_pwm10; /* Logical PWM in 0.1% units. */
    uint32_t pid_seq;
    uint32_t pid_gains[6]; /* L Kp/Ki/Kd, R Kp/Ki/Kd, scaled by REMOTE_GAIN_SCALE. */
    uint16_t target_mm_s;
    float left_mm_s, right_mm_s;
    uint8_t pid_active, pid_fault; /* 1=stale loop,2=encoder,3=stall,4=overspeed. */
    uint8_t trial_state,trial_reason; /* 0idle,1running,2distance reached,3cancelled,4fault. */
    float trial_left_mm,trial_right_mm;
    uint32_t trial_elapsed_ms;
    uint16_t trial_target_mm;
    float brake_at_mm,brake_speed_mm_s,brake_coast_mm,brake_model_ms;
    uint8_t brake_active;
    float left_pwm_percent,right_pwm_percent; /* Full-precision PID command. */
    uint8_t speed_guard_action; /* 0normal,1speed warning,2invalid feedback. */
    uint32_t speed_cuts;
    uint32_t limit_seq,limit_curve,limit_accel; /* A* test limits, used at the next start. */
} RemoteControlState;
extern volatile RemoteControlState remote_control;
void RemoteControl_Init(void);
void RemoteControl_Task(void);
uint8_t RemoteControl_IdleRangeScan(void);
void RemoteControl_WatchdogTick(void);
void RemoteControl_ButtonTick(uint8_t pressed);
/* id,state(0idle/1running/2settling/3done/4invalid),command,L/R/mean x10 mm. */
void RemoteControl_ManualDistance(int32_t values[8]);
/* Rotates through the last 8 completed manual/distance runs, independent of telemetry cadence. */
/* command is ASCII F/B for manual; T/U/V identify 20/30/50 cm trials. */
uint8_t RemoteControl_RunRecord(int32_t values[13]);
uint8_t RemoteControl_GuardTrace(int32_t values[19]);
void RemoteControl_GuardTraceSent(void);
/* Normal-drive 20 ms logging, no additional motor commands. */
void RemoteControl_SpeedTraceInfo(int32_t values[18]);
uint8_t RemoteControl_SpeedTraceRow(uint16_t index,int32_t values[11]);
void RemoteControl_SpeedTraceSent(uint16_t rows);
uint16_t RemoteControl_SpeedTraceLimit(void);
void RemoteControl_SpeedTraceZeroIO(uint32_t values[5]);
#endif
