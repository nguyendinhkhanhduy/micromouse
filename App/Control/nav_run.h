#ifndef NAV_RUN_H
#define NAV_RUN_H
#include "path_follow.h"
#include <stddef.h>
#define NAV_RUN_PATH_CAPACITY 256U
#define NAV_RUN_TRAVEL_LIMIT_MM 0.0f /* 0: follow the whole planned route. */
#define NAV_RUN_TIME_LIMIT_MS 0U /* 0: no fixed-duration trial cut-off. */
#define NAV_RUN_REPLAN_RETRY_MS 250U /* nonblocking interval while motors are off */
#define NAV_RUN_MAX_DUTY_PERCENT 100.0f
/* O mode, replanning from inside the planning clearance. */
#define NAV_RUN_START_CLEARANCE_MM 68.0f
#define NAV_RUN_START_EXIT_STEP_MM 5.0f
#define NAV_RUN_START_EXIT_MAX_MM 25.0f
/* O mode must reach the finish. */
#define NAV_RUN_STUCK_FORGET 3U
#define NAV_RUN_STUCK_IGNORE 6U
#define NAV_RUN_STUCK_EXIT_MAX_MM 150.0f
/* The right-lane preference after the grid search put the route close beside a block in the host audit. */
#define NAV_RUN_PREFER_RIGHT_LANE 0
/* rolling hand-over to a new route (see RollOn in nav_run.c). */
#define NAV_RUN_ROLL_HEADING_RAD .35f
#define NAV_RUN_ROLL_SPEED_TOL_MM_S 30.0f
/* random blocks on known spots (nav_random_spots). */
#define NAV_RUN_SPOT_HALF_MM 50.0f
#define NAV_RUN_SPOT_MATCH_MM 70.0f
#define NAV_RUN_SPOT_RADIUS_MM 71.0f
/* within this of an undecided spot square, the printed-block margin stays at OBSTACLE_FIXED_MARGIN_MM at any range (see FixedMarginFor). */
#define NAV_RUN_SPOT_FAR_GAP_MM 50.0f
/* two moving sightings of the same undecided spot this close in time confirm it. */
#define NAV_RUN_SPOT_CONFIRM_MS 600U
/* a hit this close to a recorded spot block belongs to that block. */
#define NAV_RUN_SPOT_TAKEN_CLEAR_MM 40.0f
/* Gyro calibration reads every new MPU sample (100 Hz, 10 ms); tracking keeps 20 ms. */
#define NAV_RUN_CAL_PERIOD_MS 10U
/* A wheel already rolling may use the fast ramp; starts stay gentle. */
#define NAV_RUN_ROLLING_MM_S 30.0f
#define NAV_RUN_FAST_RISE_PERCENT_PER_S 200.0f
#define NAV_RUN_START_RISE_PERCENT_PER_S 200.0f
/* PWM feed-forward, deliberately below log fit (duty = 6..7.2 + 0.081..0.085 v + 0.012 a) so PI always adds rather than fights it. */
#define NAV_RUN_FF_BASE_PERCENT 5.0f
#define NAV_RUN_FF_SPEED .065f
#define NAV_RUN_FF_ACCEL .007f
/* Full-route tracking; the fixed initial pose must match placement on arming. */
typedef enum {NAV_RUN_IDLE,NAV_RUN_CALIBRATING,NAV_RUN_TRACKING,NAV_RUN_DONE,NAV_RUN_FAULT,NAV_RUN_SETTLING,NAV_RUN_SCANNING,NAV_RUN_REPLANNING} NavRunPhase;
typedef enum {NAV_RUN_OK,NAV_RUN_MAP_ERROR,NAV_RUN_IMU_ERROR,NAV_RUN_NOT_STILL,
 NAV_RUN_LOOP_TIMEOUT,NAV_RUN_TRACK_ERROR,NAV_RUN_STALL,NAV_RUN_UNUSED_7, /* 7: was the obstacle fault, removed; kept so later codes keep their numbers */

 NAV_RUN_LIMIT,NAV_RUN_TIMEOUT,NAV_RUN_ENCODER_ERROR} NavRunError;
/* avoid_plan[0] in telemetry: where obstacle handling stands or stopped. */
typedef enum {NAV_AVOID_IDLE,NAV_AVOID_CONFIRMING,NAV_AVOID_NOISE,NAV_AVOID_PLANNING,
 NAV_AVOID_POSE_UNSAFE,NAV_AVOID_START_BLOCKED,NAV_AVOID_REJOIN_BLOCKED,NAV_AVOID_NO_PATH,
 NAV_AVOID_CURVE_REJECTED,NAV_AVOID_REJOINED,NAV_AVOID_TO_GOAL,NAV_AVOID_KEPT,
 NAV_AVOID_CONFIRM_FAILED,NAV_AVOID_NOISY,
 NAV_AVOID_FALSE_ECHO,NAV_AVOID_PARTIAL,NAV_AVOID_PARTIAL_END,
 NAV_AVOID_LOCKED_STOP, /* 17: second conflicting surface while one is unverified */
 NAV_AVOID_RETREAT_BLOCKED, /* 18: recovery needed a reverse the map does not allow */
 NAV_AVOID_RECOVERY_EXHAUSTED, /* 19: all OBSTACLE_BACK_LIMIT reverses used */
 NAV_AVOID_BACKING, /* 20: reversing */
 NAV_AVOID_BACK_WAIT, /* 21: stopped after the reverse, waiting for still wheels */
 NAV_AVOID_CONFLICT, /* 22: surface unlike the locked block added, unverified, planning */
 NAV_AVOID_WAIT_CLEAR} NavAvoidStage; /* 23: standing still while a surface unlike the locked block may clear */
typedef struct {
 unsigned char ready;NavRunPhase phase;NavRunError error;NavResult plan_result;
 unsigned short length,waypoint,calibration_samples,calibration_rejected;
 float gyro_noise_dps;
 uint8_t encoder_reason; /* 1=wheel jump,2=yaw jump,3=opposite sign,4=delta mismatch,5=init,6=sustained yaw mismatch */
 float step_left_mm,step_right_mm,step_encoder_rad,step_gyro_rad;
 uint32_t step_ms;int8_t fault_left_duty,fault_right_duty;
 FollowPose pose;float gyro_bias_dps,travel_mm,left_speed,right_speed;
 float left_target,right_target,left_pwm_percent,right_pwm_percent;
 float tracking_error_mm,heading_error_rad,speed_scale;
 uint32_t pid_gains[6]; /* PWM percent/(mm/s), scaled by 1e6 like remote PID. */
 uint16_t target_mm_s;
 uint8_t warning_flags; /* 1 tracking,2 clearance,4 heading,8 encoder,16 detour rejected,32 gyro near full scale */
 uint8_t follow_reason; /* 1curve invalid,3off curve,4map clearance,5heading. */
 uint8_t obstacle_mode,scan_index,range_warning_mask,confidence_samples; /* corroborating moving/stationary echoes, 0-2 */
 uint16_t replans,scan_count;
 /* Last confirmed obstacle: result 1pending/2success/3no grid path/4curve rejected. 5 remaining route still clear and kept/6 echo could not be confirmed. */
 uint32_t obstacle_ms,confirm_ms,grid_plan_ms,curve_plan_ms;
 int32_t obstacle_x_mm,obstacle_y_mm;
 uint8_t obstacle_sensor,replan_result;
 uint8_t avoid_stage; /* NavAvoidStage */
 /* Last replan: start 1=own cell,2=neighbour cell,3=blocked. */
 uint8_t avoid_start,avoid_tried,avoid_blocked,avoid_no_path,avoid_curve;
 int32_t rejoin_x_mm,rejoin_y_mm;
 uint8_t stalled_warning; /* No progress >3 s is diagnostic, not a run cut-off. */
 int32_t stop_diagnostics[7]; /* error, L/R ref x10, L/R speed x10, L/R PWM x1e6 */
 signed char left_duty,right_duty;
 unsigned char imu_reason,imu_retries; /* 1=not ready,2=I2C,3=invalid,4=NaN,5=saturation */
 unsigned char imu_hal_status;uint32_t imu_i2c_error,imu_read_ms;float imu_gz_dps;
 /* random-block spots, bit k = spot k+1 (nav_random_spots). */
 uint8_t spot_taken,spot_free,blocks_found;
} NavRunState;
extern volatile NavRunState nav_run;
extern NavCell nav_run_path[NAV_RUN_PATH_CAPACITY];
/* Build the fixed trial route once, before UART remote control is armed. */
void NavRun_BootPlan(void);
extern volatile uint32_t nav_run_plan_ms;
void NavRun_Prepare(void);
/* Opt-in, motors off. P keeps the existing tracking route; O scans/replans. */
void NavRun_SetObstacleMode(uint8_t enabled);
/* Main loop only. Does not start/restart motion or change the pose origin. */
void NavRun_SetFastZone(uint8_t on); /* default on; host tests of obstacle handling turn it off */
/* default on: two random blocks snapped to nav_random_spots. */
void NavRun_SetRandomSpots(uint8_t on);
void NavRun_Configure(const volatile uint32_t gains[6],uint16_t target_mm_s);
/* Curve speed and accel/brake test limits, applied while motors are off. */
void NavRun_SetLimits(uint32_t curve_mm_s,uint32_t accel_mm_s2);
void NavRun_Enable(unsigned char enable);
uint8_t NavRun_WantsScan(void);
/* One dashboard frame of the survey saved in flash (survey_frame.h). */
int NavRun_FormatSurvey(char *buffer,size_t capacity,uint32_t now,unsigned offset,unsigned *next);
/* Preferred sensor for one moving recheck or stationary confirmation; -1 uses rotation. */
int NavRun_ConfirmationSensor(void);
/* 1 while a surface that contradicts the locked block is in the map but not yet verified. */
uint8_t NavRun_ConflictPending(void);
uint8_t NavRun_Planning(void); /* no new ToF shot may start */
void NavRun_ShotStarted(unsigned sensor);
void NavRun_ShotEnded(unsigned sensor);
void NavRun_Task(void);
void NavRun_TraceTask(void); /* main loop, including after STOP/mode exit */
void NavRun_WatchdogTick(void);
void NavRun_ReportBegin(void);
void NavRun_ReportEnd(void);
#endif
