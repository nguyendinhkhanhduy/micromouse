#pragma once

#include "remote_control.h"
#include "robot_geometry.h"
#include "wheel_pid.h"
#include "speed_guard.h"
#include "brake_model.h"
#include "motor_ident.h"
#include <math.h>
#include <stdlib.h>
#include "nav_run.h"
#include "motion_check.h"
#include "n20_test.h"
#include "vl53_test.h"
#include "mpu_test.h"
#include "ir_test.h"
#include "telemetry_test.h"
#include "avoid_test.h" /* Reuse calibrated wheel polarity signs. */

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim3, htim4;
#include "nav_trace.h"
#define speed_trace drive_trace_storage.manual

extern volatile uint8_t remote_turn_active;
extern volatile uint8_t remote_turn_latched;
extern uint16_t remote_turn_left_start;
extern uint16_t remote_turn_right_start;
extern uint32_t remote_turn_started;
extern uint16_t remote_turn_left_previous;
extern uint16_t remote_turn_right_previous;
extern float remote_turn_speed_target;
extern uint32_t remote_turn_imu_tick;
extern float remote_turn_bias;
extern float remote_turn_yaw;
extern float remote_turn_previous_rate;
int32_t Remote_TurnDelta(uint16_t now, uint16_t before);
extern volatile uint8_t remote_auto_requested;
extern volatile uint8_t remote_local_route;
extern volatile uint8_t remote_button_stop;
typedef struct {
    int32_t left,right;
    uint32_t id,started,stopped,last_move,finished;
    uint16_t previous_left,previous_right;
    uint8_t state,command,quality;
} ManualDistance;
extern volatile ManualDistance remote_manual_distance;
extern uint8_t remote_rx_byte;
extern uint8_t remote_applied;
extern uint8_t remote_applied_duty;
extern volatile uint32_t remote_last_motion;
extern volatile uint8_t remote_rx_fault;
extern volatile uint8_t remote_watchdog_busy;
extern uint32_t remote_last_report;
extern uint32_t remote_neutral_since;
extern uint8_t remote_waiting_neutral;
extern uint16_t remote_straight_left_previous;
extern uint16_t remote_straight_right_previous;
extern float remote_straight_left_mm;
extern float remote_straight_right_mm;
extern uint32_t remote_straight_tick;
extern uint32_t remote_left_progress_tick;
extern uint32_t remote_right_progress_tick;
extern uint32_t remote_last_pid_report;
extern float remote_left_progress;
extern float remote_right_progress;
extern float remote_speed_target;
extern WheelPID remote_wheel_pid[2];
extern volatile uint32_t remote_endpoint_brake_until;
extern volatile uint8_t remote_trial_odometry_active;
extern uint16_t remote_trial_left_previous;
extern uint16_t remote_trial_right_previous;
extern int32_t remote_trial_left_counts;
extern int32_t remote_trial_right_counts;
extern BrakeModel remote_trial_brake_model;
extern float remote_trial_velocity;
extern float remote_trial_speed_position;
extern uint32_t remote_trial_speed_tick;
extern uint8_t remote_trial_full_brake;
extern SpeedGuard remote_speed_guard;
extern uint8_t remote_guard_trace_valid;
extern uint8_t remote_guard_trace_pending;
extern volatile uint8_t remote_trial_latched;
extern uint8_t remote_trial_command;
extern uint16_t remote_run_trial_target;
extern uint32_t remote_trial_timeout_ms;
extern uint32_t remote_trial_requested_at;
extern int32_t remote_run_counts[2];
extern uint32_t remote_run_id;
extern uint32_t remote_run_started;
extern uint8_t remote_run_slots;
extern uint8_t remote_run_write;
extern uint8_t remote_run_read;
extern volatile uint8_t remote_run_command;
extern volatile uint8_t remote_run_stop_reason;
extern float remote_run_peak_left;
extern float remote_run_peak_right;
extern int remote_run_pwm_left;
extern int remote_run_pwm_right;
extern volatile uint8_t remote_speed_trace_requested;
extern volatile uint16_t remote_speed_trace_requested_limit;
extern uint16_t remote_speed_trace_limit;
extern uint32_t remote_speed_trace_zero_io[5];
extern uint32_t remote_speed_trace_id;
extern uint32_t remote_speed_trace_dropped;
extern uint16_t remote_speed_trace_count;
extern uint16_t remote_speed_trace_sent;
extern uint8_t remote_speed_trace_active;
extern uint8_t remote_speed_trace_pending;
extern uint8_t remote_speed_trace_changed;
void Remote_RunStop(uint8_t reason);
void Remote_RunFinish(void);
extern uint8_t remote_tuning_active;
extern volatile uint32_t remote_tuning_pending[8];
extern volatile uint32_t remote_tuning_pending_scale;
extern volatile uint8_t remote_tuning_ready;
extern volatile uint8_t remote_auto_applied;
extern volatile uint8_t remote_auto_restart;
void Remote_CancelAuto(void);
void Remote_ManualDistanceBegin(uint8_t command);
void Remote_ManualDistanceTick(void);
void Remote_GuardCapture(uint8_t action,uint32_t dt_ms,int32_t dl,int32_t dr);
void Remote_SpeedTraceBegin(uint8_t command,uint16_t distance,uint32_t start,uint16_t limit);
void Remote_TrialBrake(float position,float velocity);
void Remote_TurnEnd(uint8_t result);
uint8_t Remote_Motion(uint8_t c);
