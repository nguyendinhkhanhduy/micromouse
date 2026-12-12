#include "nav_run.h"
#include "n20_test.h"
#include "mpu_test.h"
#include "vl53_test.h"
#include "odometry.h"
#include "robot_geometry.h"
#include "avoid_test.h"
#include "wheel_pid.h"
#include "nav_trace.h"
#include "range_obstacle.h"
#include "obstacle_geometry.h"
#include <math.h>
#include <stdlib.h>
#include "tof_survey.h"
extern TIM_HandleTypeDef htim3,htim4;
volatile NavRunState nav_run;
NavCell nav_run_path[NAV_RUN_PATH_CAPACITY];
static Odometry odo;static PathFollower follower;
static uint8_t route_cached;static uint16_t route_length;static NavResult route_result;
volatile uint32_t nav_run_plan_ms;
static volatile unsigned char enabled,driving,watchdog;
static volatile uint32_t heartbeat;
static uint32_t last_step,started,progress_tick,cal_started,gyro_tick;
static float bias_mean,bias_m2,yaw_sign,previous_gyro;static uint8_t gyro_seeded;
static float previous_speed,progress,filtered_l,filtered_r,previous_ref[2];
static WheelPID wheel[2];
static uint32_t wheel_stall_ms[2];
static uint8_t wheel_silent[2]; /* O mode: encoder lost, wheel runs on feed-forward */
static uint32_t tuning_gains[6]={80000,200000,0,80000,200000,0};
#define SURVEY_CRUISE_MAX_MM_S 150U
/* Squares 3-5 hold the blocks the survey checks: drive slower for more shots. */
#define SURVEY_CHECK_CRUISE_MM_S 80U
#define SURVEY_CHECK_X0_MM 600.0f
static uint16_t tuning_speed=30;
static uint8_t obstacle_requested,route_dirty,restore_pending;
static uint8_t outer_finish_required,stuck_retries;
static uint8_t replan_waiting;
static uint32_t replan_retry_at;
static uint8_t confirm_sensor,confirm_attempts,confirm_clear,replan_begin;
static uint8_t approach_mask,approach_clear_once;
static int pending_recheck=-1;
static uint32_t last_recheck;
static uint16_t approach_mm[4];
static float confirm_range_mm;
static NavCell reachable_end;
static uint8_t escape_active,escape_exit_ready,escape_probe;
static NavXY escape_entry,escape_finish;
enum { END_NEAREST=1, END_SHORTEST, END_LANE, END_ALTERNATE };
static uint8_t endpoint_selected,endpoint_at_goal,following_partial;
static uint8_t next_exit_x,shortest_exit_x;
static uint8_t exit_failed; /* the finish-line search found no usable path */
/* a partial route ends at the reachable cell nearest the finish. */
static NavCell partial_end;static uint8_t partial_valid,partial_legs;
static uint8_t lane_failed; /* the finish lane gave no path or curve */
/* once the random blocks are confirmed they stay in the map and no further obstacle is recorded for the rest of the run.. */
static uint8_t block_locked;
/* hit k is a whole block snapped to spot hit_spot[k]-1 (0: a measured patch). */
static uint8_t hit_spot[OBSTACLE_HIT_HISTORY];
/* last moving sighting of each undecided spot, by any sensor. */
static uint8_t spot_sighted;static uint32_t spot_sighted_ms[NAV_RANDOM_SPOTS];
/* a surface confirmed at rest that is not a face of the locked block is added next to it (the map only ever grows) but stays unverified until a second echo from another place. */
static RangeObstacle conflict_hit;static uint8_t conflict_valid;static float conflict_travel;
/* A surface unlike the locked block is first waited out at rest. */
static uint8_t wait_clear;static RangeObstacle wait_hit;static uint32_t wait_epoch;static float release_range_mm;
/* Last surface that was waited out and released, to catch the same echo coming straight back. */
static uint8_t resumed_valid,resumed_sensor;static RangeObstacle resumed_hit;static float resumed_travel;
uint8_t NavRun_ConflictPending(void){return conflict_valid;}
static float yaw_gap; /* leaky sum of gyro minus encoder yaw, rad */
static uint8_t noise_count;
static float noise_travel;
static uint32_t confirm_started,quiet_since,stamp_epoch;
static uint16_t replan_cells; /* grid path waiting for its curve */
static float route_progress,replan_s; /* arc on the fixed route, mm */
static int active_shot=-1;
/* Check by turning: 0 off, 1 turning away, 2 measuring, 3 turning back. */
static uint8_t backing; /* 1 reversing, 2 standing still after the reverse */
static uint8_t retreat_refused; /* last BackUp refusal: 1 corridor, 2 limit used */
static RangeObstacle hits[OBSTACLE_HIT_HISTORY];static uint8_t hit_count,forgets,backs,muted,tight;
static FollowPose back_from;
static struct {uint16_t shots,hits;float mean,m2;} floor_echo[4];
static uint8_t floor_known;
static FollowPose emission_pose;
static float shot_danger_mm;
static float shot_stop_mm=OBSTACLE_DANGER_MM; /* stop range for this shot, grows with speed */
static NavXY approach_axle[4]; /* emission position when approach_mm was taken */
static NavXY map_offset; /* true minus estimated pose, learned from fixed blocks */
static RangeObstacle previous_hit[4];static uint32_t first_hit_ms[4];
void NavRun_SetObstacleMode(uint8_t value){if(!driving)obstacle_requested=(uint8_t)(value!=0);}

static void ResetControllers(void){wheel[0]=(WheelPID){0};wheel[1]=(WheelPID){0};previous_ref[0]=previous_ref[1]=0;previous_speed=0;wheel_stall_ms[0]=wheel_stall_ms[1]=0;}
static void Stop(void){driving=0;ResetControllers();N20_Test_Stop();nav_run.left_duty=nav_run.right_duty=0;nav_run.left_pwm_percent=nav_run.right_pwm_percent=0;nav_run.left_target=nav_run.right_target=0;}
static void CaptureTrace(uint8_t force){
 if(NavTrace_Info()->state!=1)return;
 uint16_t flags=follower.limit_flags;
 if(fabsf(nav_run.left_pwm_percent)>=99.9f||fabsf(nav_run.right_pwm_percent)>=99.9f)flags|=128;
 flags|=(uint16_t)((nav_run.imu_retries&3U)<<NAV_TRACE_RETRY_SHIFT);
 int32_t row[NAV_TRACE_COLUMNS]={(int32_t)(HAL_GetTick()-started),
  (int32_t)lroundf(nav_run.pose.x_mm*10),(int32_t)lroundf(nav_run.pose.y_mm*10),
  (int32_t)lroundf(nav_run.left_target*10),(int32_t)lroundf(nav_run.right_target*10),
  (int32_t)lroundf(nav_run.left_speed*10),(int32_t)lroundf(nav_run.right_speed*10),
  (int32_t)lroundf(nav_run.left_pwm_percent*100),(int32_t)lroundf(nav_run.right_pwm_percent*100),
  (int32_t)lroundf(follower.tracking_error_mm*100),(int32_t)lroundf(follower.heading_error_rad*1000),
  (int32_t)lroundf(follower.curvature*1e6f),follower.curve_index,(int32_t)lroundf(follower.speed_scale*1000),flags};
 NavTrace_Append(row,force);
}
void NavRun_TraceTask(void){
 if(!enabled&&NavTrace_Info()->state==1){CaptureTrace(1);NavTrace_End(2,0);}
}
static uint8_t fast_zone_enabled=1;
void NavRun_SetFastZone(uint8_t on){fast_zone_enabled=on?1:0;}
static uint8_t random_spots=1;
void NavRun_SetRandomSpots(uint8_t on){if(!driving)random_spots=on?1:0;}
void NavRun_Configure(const volatile uint32_t gains[6],uint16_t speed){
 if(!gains||speed<10)return;
 for(unsigned i=0;i<6;++i)if(gains[i]>(i%3==0?2000000U:i%3==1?5000000U:100000U))return;
 for(unsigned i=0;i<6;++i){tuning_gains[i]=gains[i];nav_run.pid_gains[i]=gains[i];}
 if(!nav_run.obstacle_mode && speed>SURVEY_CRUISE_MAX_MM_S)speed=SURVEY_CRUISE_MAX_MM_S;
 tuning_speed=nav_run.target_mm_s=speed;
 if(!driving)PathFollow_SetGapCruise(speed);
 NavTrace_Config(tuning_gains,tuning_speed);
}
static void Fault(NavRunError e){
 nav_run.fault_left_duty=nav_run.left_duty;nav_run.fault_right_duty=nav_run.right_duty;
 nav_run.stop_diagnostics[0]=(int32_t)e;
 nav_run.stop_diagnostics[1]=(int32_t)lroundf(nav_run.left_target*10);
 nav_run.stop_diagnostics[2]=(int32_t)lroundf(nav_run.right_target*10);
 nav_run.stop_diagnostics[3]=(int32_t)lroundf(nav_run.left_speed*10);
 nav_run.stop_diagnostics[4]=(int32_t)lroundf(nav_run.right_speed*10);
 nav_run.stop_diagnostics[5]=(int32_t)lroundf(nav_run.left_pwm_percent*1e6f);
 nav_run.stop_diagnostics[6]=(int32_t)lroundf(nav_run.right_pwm_percent*1e6f);
 CaptureTrace(1);NavTrace_End(3,(uint8_t)e);
 Stop();nav_run.error=e;nav_run.phase=NAV_RUN_FAULT;
}
void NavRun_SetLimits(uint32_t curve,uint32_t accel){if(!driving)(void)PathFollow_SetLimits(curve,accel);}
void NavRun_Enable(unsigned char e){enabled=e;if(!e){driving=0;GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;}}
void NavRun_WatchdogTick(void){if(driving&&HAL_GetTick()-heartbeat>=100){GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;driving=0;watchdog=1;}}
static void Encoders(float *dl,float *dr,float *da){
 float l=odo.left_mm,r=odo.right_mm,a=odo.heading_rad;
 Odometry_Update(&odo,(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),(uint16_t)__HAL_TIM_GET_COUNTER(&htim4));
 *dl=odo.left_mm-l;*dr=odo.right_mm-r;*da=remainderf(odo.heading_rad-a,2*ROBOT_PI);
}
static void PoseStep(float dl,float dr,float da){
 float old=nav_run.pose.yaw_rad;
 nav_run.pose.x_mm+=(dl+dr)*.5f*cosf(old+da*.5f);
 nav_run.pose.y_mm+=(dl+dr)*.5f*sinf(old+da*.5f);
 nav_run.pose.yaw_rad=remainderf(old+da,2*ROBOT_PI);
 nav_run.travel_mm+=(fabsf(dl)+fabsf(dr))*.5f;
}
void NavRun_BootPlan(void){
 NavTrace_Reset();
 /* No heavy planner work on a P command. */
 enabled=driving=0;Stop();route_cached=0;route_dirty=restore_pending=0;
 PathFollow_SetSurveyRoute(0);PathFollow_SetGapSpeed(0);
 uint32_t before=HAL_GetTick();uint16_t n=0;
 Nav_Init();(void)PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX);route_result=Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},nav_run_path,NAV_RUN_PATH_CAPACITY,&n);
 if(route_result==NAV_OK&&PathFollow_BuildTerminals(nav_run_path,n)<2){route_result=NAV_NO_PATH;n=0;}
 route_length=n;nav_run_plan_ms=HAL_GetTick()-before;route_cached=1;
}
void NavRun_Prepare(void){
 NavRun_TraceTask();
 enabled=driving=watchdog=0;Stop();nav_run=(NavRunState){0};
 outer_finish_required=stuck_retries=0;replan_waiting=0;replan_retry_at=0;
 SurveyBegin();
 nav_run.plan_result=route_cached?route_result:NAV_INVALID;
 nav_run.length=route_length;nav_run.obstacle_mode=obstacle_requested;restore_pending=route_dirty;
 if(!route_cached||nav_run.plan_result!=NAV_OK||route_length<2){Fault(NAV_RUN_MAP_ERROR);return;}
 if(!n20_test.ready||!mpu_test.ready){Fault(NAV_RUN_IMU_ERROR);return;}
 if(!Odometry_Reset(&odo,(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),(uint16_t)__HAL_TIM_GET_COUNTER(&htim4))){Fault(NAV_RUN_ENCODER_ERROR);return;}
 nav_run.pose=(FollowPose){NAV_START_X_MM,NAV_TERMINAL_Y_MM,ROBOT_PI*.5f};
 /* P records the survey on its own route; O keeps the button route. */
 PathFollow_SetSurveyRoute(!nav_run.obstacle_mode);
 PathFollow_SetGapSpeed(nav_run.obstacle_mode);
 if(!restore_pending && PathFollow_BuildTerminals(nav_run_path,route_length)<2){Fault(NAV_RUN_MAP_ERROR);return;}
 PathFollow_ResetTerminals(&follower);follower.warning_only=follower.run_on=1;ResetControllers();filtered_l=filtered_r=0;
 nav_run.target_mm_s=tuning_speed;
 for(unsigned i=0;i<6;++i)nav_run.pid_gains[i]=tuning_gains[i];
 bias_mean=bias_m2=0;progress=0;yaw_sign=1;gyro_seeded=0;
 last_step=started=progress_tick=cal_started=HAL_GetTick();
 active_shot=-1;route_progress=0;noise_count=0;resumed_valid=0;noise_travel=yaw_gap=0;wheel_silent[0]=wheel_silent[1]=0;map_offset=(NavXY){0,0};
 approach_mask=approach_clear_once=spot_sighted=0;
 pending_recheck=-1;last_recheck=HAL_GetTick()-OBSTACLE_RECHECK_INTERVAL_MS;
 escape_active=escape_exit_ready=0;
 floor_known=0;for(unsigned i=0;i<4;++i){floor_echo[i].shots=floor_echo[i].hits=0;floor_echo[i].mean=floor_echo[i].m2=0;}
 backing=hit_count=forgets=backs=muted=tight=following_partial=block_locked=conflict_valid=partial_valid=partial_legs=retreat_refused=wait_clear=0;
 nav_run.ready=1;nav_run.phase=NAV_RUN_CALIBRATING;
}
static float WheelStep(unsigned i,float ref,float speed,float dt,float ref_accel){
 if(fabsf(ref)<1){wheel[i]=(WheelPID){0};previous_ref[i]=0;return 0;}
 if(!tuning_gains[i*3]&&!tuning_gains[i*3+1]&&!tuning_gains[i*3+2]){wheel[i]=(WheelPID){0};previous_ref[i]=0;return 0;}
 if(ref*previous_ref[i]<=0){
  wheel[i]=(WheelPID){.previous_speed=(ref>0?speed:-speed)};
  wheel_stall_ms[i]=0;
 }
 previous_ref[i]=ref;
 int direction=ref>0?1:-1;
 unsigned g=i*3;
 float rise=direction*speed>NAV_RUN_ROLLING_MM_S?NAV_RUN_FAST_RISE_PERCENT_PER_S:NAV_RUN_START_RISE_PERCENT_PER_S;
 float ff=fmaxf(0,NAV_RUN_FF_BASE_PERCENT+NAV_RUN_FF_SPEED*fabsf(ref)+NAV_RUN_FF_ACCEL*ref_accel);
 /* Without feedback the integral would climb to full power and spin the car. */
 if(wheel_silent[i]){
  if(direction*speed>.25f*fabsf(ref))wheel_silent[i]=0;
  else{
   wheel[i]=(WheelPID){.previous_speed=direction*speed};
   return direction*fminf(1.35f*ff,60.0f); /* 290 mm/s took 31-34 % */
  }
 }
 return direction*WheelPID_StepFeedForward(&wheel[i],fabsf(ref),direction*speed,dt,
  tuning_gains[g]/1e6f,tuning_gains[g+1]/1e6f,tuning_gains[g+2]/1e6f,NAV_RUN_MAX_DUTY_PERCENT,rise,ff);
}
/* Evaluate the command actually applied over the preceding sample interval. */
static uint8_t WheelStalled(unsigned i,float ref,float pwm,float speed,uint32_t elapsed){
 if(fabsf(ref)<10.0f||pwm*ref<=0||speed*(ref>0?1:-1)>2.0f){
  wheel_stall_ms[i]=0;
 }else{
  wheel_stall_ms[i]+=elapsed;
 }
 return wheel_stall_ms[i]>=800U;
}
/* Re-check under the mask: a stop from an interrupt always wins. */
static void ApplyWheels(float l,float r){
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(enabled&&!watchdog){
  heartbeat=HAL_GetTick();
  if(l!=nav_run.left_pwm_percent||r!=nav_run.right_pwm_percent){N20_SetDriveClosedLoopHold(l*AVOID_LEFT_POLARITY,r*AVOID_RIGHT_POLARITY);}
  nav_run.left_pwm_percent=l;nav_run.right_pwm_percent=r;
  nav_run.left_duty=(int8_t)lroundf(l);nav_run.right_duty=(int8_t)lroundf(r);driving=1;
 }
 __set_PRIMASK(irq);
}
/* no stall stops a run: a wheel whose encoder is silent or that does not turn only warns and runs on capped feed-forward. */
static void NoteStall(float lref,float rref,uint32_t elapsed){
 uint8_t l=WheelStalled(0,lref,nav_run.left_pwm_percent,filtered_l,elapsed);
 uint8_t r=WheelStalled(1,rref,nav_run.right_pwm_percent,filtered_r,elapsed);
 if(l)wheel_silent[0]=1;
 if(r)wheel_silent[1]=1;
 if(l||r)nav_run.warning_flags|=64;
}
void NavRun_ReportBegin(void){Stop();}
void NavRun_ReportEnd(void){
 if(!nav_run.ready)return;
 float dl,dr,da;Encoders(&dl,&dr,&da);PoseStep(dl,dr,da);
 last_step=HAL_GetTick();gyro_seeded=0;ResetControllers();filtered_l=filtered_r=0;
}
static uint8_t ReadImu(void){
 HAL_StatusTypeDef status=MPU_Test_ReadNow(10);
 nav_run.imu_hal_status=(uint8_t)status;nav_run.imu_i2c_error=mpu_test.i2c_error;
 nav_run.imu_read_ms=mpu_test.read_ms;nav_run.imu_gz_dps=mpu_test.gz_dps;
 nav_run.imu_reason=!mpu_test.ready?1:status!=HAL_OK?2:!mpu_test.valid?3:
     !isfinite(mpu_test.gz_dps)?4:0;
 if(nav_run.imu_reason==0&&fabsf(mpu_test.gz_dps)>=MPU_GYRO_CLIP_DPS)nav_run.warning_flags|=32;
 return nav_run.imu_reason==0;
}
/* These functions run only with motor power disabled. */
static void ResumeAfterScan(void){
 follower.speed_mm_s=follower.omega=follower.left_mm_s=follower.right_mm_s=follower.accel_state=follower.accel_plan=0;
 follower.measured_speed_mm_s=0;follower.wheel_feedback_valid=0;
 ResetControllers();active_shot=-1;
 progress_tick=HAL_GetTick();nav_run.phase=NAV_RUN_TRACKING;
}
static void RestoreRoute(void){
 Stop();Nav_Init();uint16_t n=0;
 NavResult result=Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},nav_run_path,NAV_RUN_PATH_CAPACITY,&n);
 if(result!=NAV_OK||PathFollow_BuildTerminals(nav_run_path,n)<2){Fault(NAV_RUN_MAP_ERROR);return;}
 route_length=nav_run.length=n;route_result=nav_run.plan_result=result;
 PathFollow_ResetTerminals(&follower);follower.warning_only=follower.run_on=1;restore_pending=route_dirty=0;
 last_step=HAL_GetTick();gyro_seeded=0;
}
int NavRun_FormatSurvey(char *buffer,size_t capacity,uint32_t now,unsigned offset,unsigned *next){
 return SurveyReport(buffer,capacity,now,offset,next);
}
uint8_t NavRun_WantsScan(void){
 return enabled && (nav_run.obstacle_mode || SurveyRecording()) &&
        ((nav_run.phase==NAV_RUN_TRACKING && !(block_locked && follower.finish_sprint)) || nav_run.phase==NAV_RUN_SCANNING);
}
int NavRun_ConfirmationSensor(void){
 if(NavRun_WantsScan()&&nav_run.phase==NAV_RUN_TRACKING&&pending_recheck>=0){
  if(vl53_test[pending_recheck].ready&&!(muted&(1U<<pending_recheck)))return pending_recheck;
  pending_recheck=-1;
 }
 if(!NavRun_WantsScan()||nav_run.phase!=NAV_RUN_SCANNING||backing||confirm_sensor>=4||
    (muted&(1U<<confirm_sensor))||HAL_GetTick()-quiet_since<OBSTACLE_SETTLE_MS)return -1;
 return confirm_sensor;
}
/* Planning blocks the main loop for longer than a shot may stay unserviced (120 ms). */
uint8_t NavRun_Planning(void){
 return enabled && nav_run.ready && (nav_run.phase==NAV_RUN_REPLANNING || restore_pending);
}
void NavRun_ShotStarted(unsigned i){
 if(i>=4 || !NavRun_WantsScan())return;
 /* A confirming shot must be emitted after the car has come to rest. */
 if(nav_run.phase==NAV_RUN_SCANNING && (backing||HAL_GetTick()-quiet_since<OBSTACLE_SETTLE_MS))return;
 active_shot=(int)i;emission_pose=nav_run.pose;
 if((int)i==pending_recheck){pending_recheck=-1;last_recheck=HAL_GetTick();}
 if(nav_run.phase==NAV_RUN_TRACKING){
  float measured=fmaxf(fabsf(filtered_l),fabsf(filtered_r));
  float target=fmaxf(fabsf(nav_run.left_target),fabsf(nav_run.right_target));
  float v=fmaxf(measured,target);
  float brake=fminf(PATH_BRAKE_MM_S2,PathFollow_BrakeRate());
  shot_danger_mm=fminf(OBSTACLE_MAP_RANGE_MM,OBSTACLE_STOP_RESERVE_MM+
        v*(PATH_BRAKE_RESPONSE_S+OBSTACLE_SCAN_ALLOWANCE_S)+v*v/(2*brake));
  shot_stop_mm=fminf(shot_danger_mm,OBSTACLE_STOP_RESERVE_MM+
        v*((i==1||i==2?OBSTACLE_STOP_LATENCY_FORWARD_S:OBSTACLE_STOP_LATENCY_OUTER_S)+OBSTACLE_STOP_COAST_S)
        +v*v/(2*brake));
 }else shot_stop_mm=OBSTACLE_DANGER_MM;
}
static void StoreHit(unsigned i,RangeObstacle hit){
 nav_run.obstacle_sensor=(uint8_t)i;
 nav_run.obstacle_x_mm=(int32_t)lroundf(hit.x_mm);
 nav_run.obstacle_y_mm=(int32_t)lroundf(hit.y_mm);
}
static void BeginConfirm(unsigned i,RangeObstacle hit){
 pending_recheck=-1;
 Stop();backing=0;wait_clear=0;
 approach_mm[i]=0; /* previous_hit now belongs to stationary confirmation */
 previous_hit[i]=hit;first_hit_ms[i]=confirm_started=quiet_since=HAL_GetTick();
 confirm_sensor=(uint8_t)i;confirm_attempts=confirm_clear=nav_run.confidence_samples=0;
 StoreHit(i,hit);nav_run.replan_result=0;
 nav_run.avoid_stage=NAV_AVOID_CONFIRMING;nav_run.phase=NAV_RUN_SCANNING;
}
static void ClearConfirmed(unsigned i);
/* An echo that could not be confirmed is not recorded and no longer stops the run. */
static void ConfirmFailed(void){
 nav_run.replan_result=6;nav_run.warning_flags|=16;
 ClearConfirmed(confirm_sensor);
}
/* Echoes of this sensor were proved false: drive on without it. */
static void Distrust(unsigned i,uint8_t stage){
 approach_mask&=(uint8_t)~(1U<<i);
 muted|=(uint8_t)(1U<<i);nav_run.range_warning_mask|=(uint8_t)(1U<<i);nav_run.warning_flags|=128;
 if((muted&6U)==6U){
  (void)stage;muted&=(uint8_t)~6U;noise_count=0;nav_run.replan_result=6;nav_run.warning_flags|=16;
 }
 nav_run.avoid_stage=NAV_AVOID_NOISE;
 NavRun_ReportEnd();ResumeAfterScan();
}
/* 1.5 cells bound the grid rounding of a stamped patch. */
static uint8_t OnRoute(RangeObstacle hit){
 return PathFollow_NearRoute(&follower,(NavXY){hit.x_mm,hit.y_mm},
                             NAV_CLEARANCE_MM+fmaxf(hit.radius_mm,OBSTACLE_MODEL_RADIUS_MM)+1.5f*NAV_CELL_MM);
}
/* A confirmed point is checked against the printed blocks again, at the pose-aligned position and with the margin the first sighting used. */
static float FixedMarginFor(RangeObstacle hit,uint16_t mm);
static uint8_t NearFixedPoint(RangeObstacle hit,uint16_t mm){
 float x=hit.x_mm+map_offset.x_mm,y=hit.y_mm+map_offset.y_mm;
 float margin=FixedMarginFor(hit,mm);
 return Nav_NearFixed(hit.x_mm,hit.y_mm,margin)||Nav_NearFixed(x,y,margin);
}
static uint8_t SameBlock(RangeObstacle hit){
 for(unsigned k=0;k<hit_count;++k)
  if(hypotf(hits[k].x_mm-hit.x_mm,hits[k].y_mm-hit.y_mm)<OBSTACLE_SAME_BLOCK_MM)return 1;
 return 0;
}
/* the random blocks stand on known spots. */
static float SpotGap(unsigned k,float x,float y){
 float dx=fmaxf(fabsf(x-nav_random_spots[k].x_cm*10.0f)-NAV_RUN_SPOT_HALF_MM,0.0f);
 float dy=fmaxf(fabsf(y-nav_random_spots[k].y_cm*10.0f)-NAV_RUN_SPOT_HALF_MM,0.0f);
 return hypotf(dx,dy);
}
static int NearestSpot(RangeObstacle hit){
 int best=-1;float gap=NAV_RUN_SPOT_MATCH_MM;
 if(!random_spots)return -1;
 for(unsigned k=0;k<NAV_RANDOM_SPOTS;++k){
  float g=fminf(SpotGap(k,hit.x_mm,hit.y_mm),SpotGap(k,hit.x_mm+map_offset.x_mm,hit.y_mm+map_offset.y_mm));
  if(g<=gap){gap=g;best=(int)k;}
 }
 return best;
}
/* A face of a block already recorded on its spot: nothing new. */
static uint8_t SpotTaken(RangeObstacle hit){
 int k=NearestSpot(hit);
 return k>=0&&(nav_run.spot_taken&(1U<<k));
}
/* a hit squarely on a spot not yet decided (neither taken nor empty) keeps the base margin around printed blocks at any range instead of the one that grows with range. */
/* The undecided spot this hit lands on (within NAV_RUN_SPOT_FAR_GAP_MM), or -1. */
static int UndecidedSpot(RangeObstacle hit){
 if(!random_spots)return -1;
 int best=-1;float gap=NAV_RUN_SPOT_FAR_GAP_MM,taken=1e9f;
 for(unsigned k=0;k<NAV_RANDOM_SPOTS;++k){
  float g=fminf(SpotGap(k,hit.x_mm,hit.y_mm),SpotGap(k,hit.x_mm+map_offset.x_mm,hit.y_mm+map_offset.y_mm));
  if(nav_run.spot_taken&(1U<<k)){taken=fminf(taken,g);continue;}
  if(nav_run.spot_free&(1U<<k))continue;
  if(g<=gap){gap=g;best=(int)k;}
 }
 /* spots 1 and 4 share a corner. */
 if(best>=0&&(taken<NAV_RUN_SPOT_TAKEN_CLEAR_MM||taken<=gap))return -1;
 return best;
}
static uint8_t SpotUndecided(RangeObstacle hit){return UndecidedSpot(hit)>=0;}
/* could this range come from a recorded spot block (its 100 mm square. */
static uint8_t TakenSquareInBeam(uint8_t sensor,uint16_t mm){
 static const float mount[4]={-1.00356432f,-.2181661565f,.2181661565f,1.00356432f};
 if(!nav_run.spot_taken||sensor>=4)return 0;
 float a=emission_pose.yaw_rad+mount[sensor];
 for(int pose=0;pose<2;++pose){
  float ox=emission_pose.x_mm+(pose?map_offset.x_mm:0),oy=emission_pose.y_mm+(pose?map_offset.y_mm:0);
  float fx=ox+OBSTACLE_FACE_DISTANCE_MM*cosf(a),fy=oy+OBSTACLE_FACE_DISTANCE_MM*sinf(a);
  for(int k=-4;k<=4;++k){
   float r=a+k*.25f*OBSTACLE_BEAM_HALF_RAD,x=fx+mm*cosf(r),y=fy+mm*sinf(r);
   for(unsigned s=0;s<NAV_RANDOM_SPOTS;++s)
    if((nav_run.spot_taken&(1U<<s))&&SpotGap(s,x,y)<=OBSTACLE_KNOWN_MARGIN_MM)return 1;
  }
 }
 return 0;
}

static float FixedMarginFor(RangeObstacle hit,uint16_t mm){
 float margin=Obstacle_FixedMargin(mm);
 return SpotUndecided(hit)?fminf(margin,OBSTACLE_FIXED_MARGIN_MM):margin;
}
static void StampHit(RangeObstacle hit){
 hit.radius_mm=tight?OBSTACLE_MODEL_RADIUS_MM:fmaxf(hit.radius_mm,OBSTACLE_MODEL_RADIUS_MM);
 (void)RangeObstacle_Stamp(&hit);
}
/* A whole block on its spot keeps its square covered, also when tight. */
static void StampBlock(RangeObstacle hit,uint8_t spot){
 if(spot)(void)RangeObstacle_Stamp(&hit);else StampHit(hit);
}
static void Accept(unsigned i,RangeObstacle hit);
static void LockedConflict(unsigned i,RangeObstacle hit);
static void BeginWait(unsigned i,RangeObstacle hit){
 wait_clear=1;wait_hit=hit;wait_epoch=Nav_RouteEpoch();confirm_clear=0;confirm_started=HAL_GetTick();
 release_range_mm=confirm_range_mm+OBSTACLE_CONFIRM_MM;
 StoreHit(i,hit);nav_run.replan_result=0;nav_run.avoid_stage=NAV_AVOID_WAIT_CLEAR;
}
/* It cleared: continue only if nothing changed and the rest of the route is still clear. */
static void WaitResume(void){
 wait_clear=0;NavRun_ReportEnd();
 resumed_valid=1;resumed_sensor=confirm_sensor;resumed_hit=wait_hit;resumed_travel=nav_run.travel_mm;
 if(Nav_RouteEpoch()==wait_epoch&&PathFollow_KeepRoute(&follower,wait_epoch,1)&&
    Nav_SegmentClear(nav_run.pose.x_mm,nav_run.pose.y_mm,nav_run.pose.x_mm,nav_run.pose.y_mm,NAV_CLEARANCE_MM)){
  nav_run.avoid_stage=NAV_AVOID_KEPT;ResumeAfterScan();return;
 }
 Stop();replan_begin=2;nav_run.replan_result=1;nav_run.avoid_stage=NAV_AVOID_PLANNING;nav_run.phase=NAV_RUN_REPLANNING;
}
/* It never cleared: record it as the unverified conflict and plan around it. */
static void WaitExpired(void){
 wait_clear=0;LockedConflict(confirm_sensor,wait_hit);
}
/* A surface confirmed at rest far from the locked block. */
static void LockedConflict(unsigned i,RangeObstacle hit){
 nav_run.warning_flags|=conflict_valid?16:0;
 conflict_hit=hit;conflict_valid=1;conflict_travel=nav_run.travel_mm;
 Accept(i,hit);
 nav_run.avoid_stage=NAV_AVOID_CONFLICT; /* planning, with a surface that is not yet verified */
}
static void RecordObstacle(unsigned i,RangeObstacle hit){
 follower.finish_sprint=1; /* kept or rebuilt route: run it to the finish with the stronger ramp */
 stamp_epoch=Nav_RouteEpoch();route_dirty=1;partial_valid=0; /* new map: old end cells prove nothing */
 if(hit_count==OBSTACLE_HIT_HISTORY){
  /* Drop the oldest measured patch; a block on its spot is never dropped. */
  unsigned drop=0;while(drop<hit_count-1U&&hit_spot[drop])++drop;
  for(unsigned k=drop+1;k<hit_count;++k){hits[k-1]=hits[k];hit_spot[k-1]=hit_spot[k];}
  --hit_count;
 }
 RangeObstacle body=hit; /* what the planner avoids; telemetry keeps the echo */
 int spot=NearestSpot(hit);
 if(spot>=0&&((nav_run.spot_taken|nav_run.spot_free)&(1U<<spot)))spot=-1;
 uint8_t new_block;
 if(spot>=0){
  /* the whole block on its spot; the other spot of its pair is empty. */
  body.x_mm=nav_random_spots[spot].x_cm*10.0f;body.y_mm=nav_random_spots[spot].y_cm*10.0f;
  body.radius_mm=NAV_RUN_SPOT_RADIUS_MM;
  nav_run.spot_taken|=(uint8_t)(1U<<spot);nav_run.spot_free|=(uint8_t)(1U<<(spot^1));
  new_block=1;
 }else{
  float dx=hit.x_mm-emission_pose.x_mm,dy=hit.y_mm-emission_pose.y_mm,d=hypotf(dx,dy);
  if(d>1.0f){body.x_mm+=OBSTACLE_BODY_DEPTH_MM*dx/d;body.y_mm+=OBSTACLE_BODY_DEPTH_MM*dy/d;}
  body.radius_mm=fmaxf(body.radius_mm,OBSTACLE_BODY_RADIUS_MM);
  new_block=!SameBlock(body); /* another face of a block already recorded is not a new block */
 }
 if(new_block&&nav_run.blocks_found<255)++nav_run.blocks_found;
 /* block_locked: all random blocks are mapped. */
 if(nav_run.blocks_found>=(random_spots?NAV_RANDOM_BLOCKS:1))block_locked=1;
 hit_spot[hit_count]=(uint8_t)(spot+1);
 hits[hit_count++]=body;
 StampBlock(body,(uint8_t)(spot>=0));
 nav_run.obstacle_ms=HAL_GetTick();
 nav_run.confirm_ms=nav_run.obstacle_ms-first_hit_ms[i];
 StoreHit(i,hit);
 nav_run.grid_plan_ms=nav_run.curve_plan_ms=0;
}
static void Accept(unsigned i,RangeObstacle hit){
 RecordObstacle(i,hit);
 nav_run.replan_result=1;nav_run.avoid_stage=NAV_AVOID_PLANNING;
 Stop();replan_begin=1;nav_run.phase=NAV_RUN_REPLANNING;
}
static void BackDone(void){
 Stop();backing=0;replan_begin=2;nav_run.avoid_stage=NAV_AVOID_PLANNING;nav_run.phase=NAV_RUN_REPLANNING;
}
/* Reverse finished: motors off, then wait until the wheels are still so the encoder pose includes the coast before the route is planned again. */
static void BackSettle(uint32_t now){
 Stop();
 /* No stop when it never settles: plan from the latest pose. */
 if(now-quiet_since>=OBSTACLE_SETTLE_MS||now-confirm_started>OBSTACLE_SETTLE_TIMEOUT_MS)BackDone();
}
static void BackStep(uint32_t now,uint32_t elapsed,float dt){
 if(now-confirm_started>OBSTACLE_BACK_TIMEOUT_MS ||
    hypotf(nav_run.pose.x_mm-back_from.x_mm,nav_run.pose.y_mm-back_from.y_mm)>=OBSTACLE_BACK_MM-5.0f){
  Stop();backing=2;nav_run.avoid_stage=NAV_AVOID_BACK_WAIT;confirm_started=quiet_since=now;return;
 }
 float v=-OBSTACLE_BACK_SPEED_MM_S;
 nav_run.left_target=nav_run.right_target=v;
 NoteStall(v,v,elapsed);
 ApplyWheels(WheelStep(0,v,filtered_l,dt,0),WheelStep(1,v,filtered_r,dt,0));
}
static void LearnFloor(unsigned i,const volatile VL53_TestState *v){
 FollowPose p=emission_pose;
 NavXY axle={p.x_mm+map_offset.x_mm,p.y_mm+map_offset.y_mm};
 if(RangeObstacle_FixedAhead((uint8_t)i,axle,p.yaw_rad)<=OBSTACLE_FLOOR_CLEAR_MM)return;
 ++floor_echo[i].shots;
 if(!v->valid || v->range_status!=0 || v->mm>=OBSTACLE_FLOOR_CLEAR_MM-40U)return;
 float d=v->mm-floor_echo[i].mean;
 ++floor_echo[i].hits;
 floor_echo[i].mean+=d/floor_echo[i].hits;floor_echo[i].m2+=d*(v->mm-floor_echo[i].mean);
}
/* Once, on reaching square 3: is this sensor looking at the floor? */
static void JudgeFloor(void){
 for(unsigned i=0;i<4;++i)if(floor_echo[i].hits>=OBSTACLE_FLOOR_MIN_HITS && 5U*floor_echo[i].hits>=3U*floor_echo[i].shots){
  float sd=sqrtf(floor_echo[i].m2/(floor_echo[i].hits-1));
  if(sd>OBSTACLE_FLOOR_MAX_SD_MM)continue;
  floor_echo[i].m2=3*sd+OBSTACLE_FLOOR_MARGIN_MM; /* half width of the band from here on */
  floor_known|=(uint8_t)(1U<<i);nav_run.warning_flags|=128;
 }
 floor_known|=0x80;
}
static uint8_t FloorEcho(unsigned i,uint16_t mm){
 return (floor_known&(1U<<i)) && fabsf(mm-floor_echo[i].mean)<=floor_echo[i].m2;
}
static void ClearConfirmed(unsigned i){
 noise_count=nav_run.travel_mm-noise_travel<OBSTACLE_NOISE_TRAVEL_MM?(uint8_t)(noise_count+1):1;
 noise_travel=nav_run.travel_mm;
 if(noise_count>=OBSTACLE_NOISE_LIMIT){noise_count=0;Distrust(i,NAV_AVOID_NOISY);return;}
 nav_run.avoid_stage=NAV_AVOID_NOISE;
 NavRun_ReportEnd();ResumeAfterScan();
}
static void ApproachClear(uint8_t bit){
 if(!block_locked){
  approach_mask&=(uint8_t)~bit;
  if(pending_recheck>=0&&(bit&(1U<<pending_recheck)))pending_recheck=-1;
  return;
 }
 if(approach_clear_once&bit)approach_mask&=(uint8_t)~bit;
 approach_clear_once|=bit;
}
/* the new route is driven without stopping only when the car can already follow it. */
static uint8_t RollOn(float speed,float yaw,uint8_t heading){
 uint16_t n;const NavCurvePoint *q=PathFollow_Curve(&n);
 if(n<2)return 0;
 if(heading&&fabsf(remainderf(q[0].heading_rad-yaw,2*ROBOT_PI))>NAV_RUN_ROLL_HEADING_RAD)return 0;
 return speed<=Nav_CurveSpeeds()[0]*.1f+NAV_RUN_ROLL_SPEED_TOL_MM_S;
}
/* Stop, wait until the wheels are still (pose keeps integrating the coast), then plan from where the car really is. */
static void StopThenPlan(void){
 Stop();backing=2;confirm_started=quiet_since=HAL_GetTick();
 nav_run.replan_result=1;nav_run.avoid_stage=NAV_AVOID_PLANNING;nav_run.phase=NAV_RUN_SCANNING;
}
/* A corroborated unknown return can start a checked rolling route. */
static void AcceptMovingHit(unsigned i,RangeObstacle hit){
 nav_run.confidence_samples=2;RecordObstacle(i,hit);
 NavXY start={nav_run.pose.x_mm,nav_run.pose.y_mm};
 float yaw=nav_run.pose.yaw_rad,sy=sinf(yaw);
 NavXY diagonal_finish;
 float rolling_speed=follower.speed_mm_s,rolling_omega=follower.omega;
 uint8_t under=PathFollow_UnderFinish(nav_run_path,start,hits,hit_count,&diagonal_finish);
 PathOuterResult outer=under?PATH_OUTER_READY:PathFollow_OuterFinish(nav_run_path,start,hits,hit_count,&diagonal_finish);
 if(outer!=PATH_OUTER_NOT_APPLICABLE){
  outer_finish_required=!under;
  if(outer==PATH_OUTER_READY&&PathFollow_BindDetour(&follower)){
   if(!RollOn(rolling_speed,yaw,1)){StopThenPlan();return;}
   follower.aligning=0;follower.speed_mm_s=rolling_speed;follower.omega=rolling_omega;
   following_partial=escape_active=0;
   follower.warning_only=follower.run_on=follower.finish_sprint=1;
   nav_run.length=2;nav_run.waypoint=0;++nav_run.replans;nav_run.plan_result=NAV_OK;
   nav_run.rejoin_x_mm=(int32_t)lroundf(diagonal_finish.x_mm);nav_run.rejoin_y_mm=(int32_t)NAV_GOAL_Y_MM;
   nav_run.replan_result=2;nav_run.avoid_stage=NAV_AVOID_TO_GOAL;return;
  }
  StopThenPlan();return;
 }

 if(PathFollow_DiagonalFinish(nav_run_path,start,yaw,hits,hit_count,&diagonal_finish)&&PathFollow_BindDetour(&follower)){
  if(!RollOn(rolling_speed,yaw,0)){StopThenPlan();return;}
  follower.aligning=0;follower.speed_mm_s=rolling_speed;follower.omega=rolling_omega;
  follower.warning_only=follower.run_on=follower.finish_sprint=1;
  nav_run.length=2;nav_run.waypoint=0;++nav_run.replans;nav_run.plan_result=NAV_OK;
  nav_run.rejoin_x_mm=(int32_t)lroundf(diagonal_finish.x_mm);nav_run.rejoin_y_mm=(int32_t)NAV_GOAL_Y_MM;
  nav_run.replan_result=2;nav_run.avoid_stage=NAV_AVOID_TO_GOAL;return;
 }

 if(start.x_mm>=NAV_EXIT_OPEN_X0_MM&&start.y_mm>0&&sy<-.1f&&fabsf(follower.omega)<.1f){
  float distance=(NAV_GOAL_Y_MM-start.y_mm)/sy;
  NavXY finish={start.x_mm+distance*cosf(yaw),NAV_GOAL_Y_MM};
  if(finish.x_mm>=NAV_EXIT_OPEN_X0_MM&&finish.x_mm<NAV_EXIT_OPEN_X1_MM&&
     Nav_SegmentClear(start.x_mm,start.y_mm,finish.x_mm,finish.y_mm,PATH_DETOUR_TURN_CLEARANCE_MM)){
   NavCell from={(uint8_t)(start.x_mm/NAV_CELL_MM),(uint8_t)(start.y_mm/NAV_CELL_MM)};
   NavCell end={(uint8_t)(finish.x_mm/NAV_CELL_MM),NAV_EXIT_CELL_Y};
   float speed=follower.speed_mm_s;
   if(PathFollow_SprintLeg(nav_run_path,from,start,end,finish)&&PathFollow_BindDetour(&follower)){
    if(!RollOn(speed,yaw,0)){StopThenPlan();return;}
    follower.aligning=0;follower.speed_mm_s=speed;follower.warning_only=follower.run_on=follower.finish_sprint=1;
    nav_run.length=2;nav_run.waypoint=0;++nav_run.replans;nav_run.plan_result=NAV_OK;
    nav_run.rejoin_x_mm=(int32_t)lroundf(finish.x_mm);nav_run.rejoin_y_mm=(int32_t)NAV_GOAL_Y_MM;
    nav_run.replan_result=2;nav_run.avoid_stage=NAV_AVOID_TO_GOAL;return;
   }
  }
 }
 NavXY finish;
 float speed=follower.speed_mm_s,omega=follower.omega;
 if(PathFollow_RollingFinish(nav_run_path,start,yaw,&finish)&&PathFollow_BindDetour(&follower)){
  if(!RollOn(speed,yaw,0)){StopThenPlan();return;}
  follower.aligning=0;follower.speed_mm_s=speed;follower.omega=omega;
  follower.warning_only=follower.run_on=follower.finish_sprint=1;
  nav_run.length=2;nav_run.waypoint=0;++nav_run.replans;nav_run.plan_result=NAV_OK;
  nav_run.rejoin_x_mm=(int32_t)lroundf(finish.x_mm);nav_run.rejoin_y_mm=(int32_t)NAV_GOAL_Y_MM;
  nav_run.replan_result=2;nav_run.avoid_stage=NAV_AVOID_TO_GOAL;return;
 }
 StopThenPlan();return;
}
void NavRun_ShotEnded(unsigned i){
 int expected=active_shot;active_shot=-1;
 if(i>=4 || expected!=(int)i || !NavRun_WantsScan())return;
 if(!nav_run.obstacle_mode){
  const volatile VL53_TestState *sample=&vl53_test[i];
  SurveyRecord(i,emission_pose,sample->ready && sample->valid && sample->range_status==0 ? sample->mm : 0);
  return;
 }
 uint8_t scanning=nav_run.phase==NAV_RUN_SCANNING;
 uint8_t bit=(uint8_t)(1U<<i);
 if(muted&bit)return;
 if(!(floor_known&0x80)){
  if(emission_pose.x_mm>=OBSTACLE_FLOOR_JUDGE_X_MM)JudgeFloor();
  else LearnFloor(i,&vl53_test[i]);
 }
 nav_run.scan_index=(uint8_t)(i+1);
 if(i==3)++nav_run.scan_count;
 const volatile VL53_TestState *reading=&vl53_test[i];
 if(!scanning&&!block_locked&&(!reading->ready||!reading->valid||reading->range_status!=0)){
  ApproachClear(bit);
 }

 if(wait_clear && scanning && i==confirm_sensor){
  /* Fresh samples only: "nothing within reach" (status 2/4) is clear, other invalid samples reset the count. */
  if(!reading->ready){confirm_clear=0;nav_run.range_warning_mask|=bit;return;}
  uint8_t nothing=!reading->valid&&(reading->range_status==2||reading->range_status==4);
  if(!nothing&&(!reading->valid||reading->range_status!=0)){confirm_clear=0;nav_run.range_warning_mask|=bit;return;}
  nav_run.range_warning_mask&=(uint8_t)~bit;
  if(!nothing&&reading->mm<=release_range_mm){confirm_clear=0;return;}
  if(++confirm_clear>=2)WaitResume();
  return;
 }
 /* Signal or phase limit with a working sensor. */
 if(reading->ready && !reading->valid && (reading->range_status==2||reading->range_status==4)){
  ApproachClear(bit);
  if(!scanning || i!=confirm_sensor)return;
  nav_run.confidence_samples=0;
  if(++confirm_clear>=3)ClearConfirmed(i);
  return;
 }
 if(!reading->ready || !reading->valid || reading->range_status!=0){
  approach_clear_once&=(uint8_t)~bit;
  nav_run.range_warning_mask|=bit;
  if(scanning && i==confirm_sensor){
   nav_run.confidence_samples=0;
   if(++confirm_attempts>OBSTACLE_RANGE_RETRIES)ConfirmFailed();
  }
  return;
 }
 nav_run.range_warning_mask&=(uint8_t)~bit;
 if(scanning && i!=confirm_sensor)return;
 RangeObstacle hit;
 uint16_t mm=reading->mm;
 if(FloorEcho(i,mm)){
  ApproachClear(bit);
  nav_run.confidence_samples=0;
  if(scanning && ++confirm_clear>=3)ClearConfirmed(i);
  return;
 }
 NavXY axle={emission_pose.x_mm,emission_pose.y_mm};
 if(!scanning){
  /* Only tells fixed blocks from the random one; the driven pose is never moved by ranges. */
  (void)RangeObstacle_Align((uint8_t)i,axle,emission_pose.yaw_rad,mm,&map_offset);
  /* Once the random block is locked, the outer beams guide lateral clearance. */
  if(block_locked&&(i==0||i==3))return;
 }
 uint16_t projected_mm=mm<OBSTACLE_MIN_RANGE_MM?OBSTACLE_MIN_RANGE_MM:mm;
 uint8_t near=(mm<=(block_locked?shot_danger_mm:OBSTACLE_MAP_RANGE_MM) || (approach_mask&bit)) && RangeObstacle_Project((uint8_t)i,(NavXY){emission_pose.x_mm,emission_pose.y_mm},
                                    emission_pose.yaw_rad,projected_mm,projected_mm,&hit);
 uint8_t projected=near; /* hit is only valid when it was projected */
 if(near && mm<projected_mm)hit.radius_mm+=projected_mm-mm;
 /* Any surface on the field that the map does not represent yet. */
 if(near){
  /* Compared with the fixed blocks at the aligned pose. */
  float x=hit.x_mm+map_offset.x_mm,y=hit.y_mm+map_offset.y_mm;
  float margin=FixedMarginFor(hit,mm);
  near=Obstacle_HitInField(x,y,hit.radius_mm) &&
       !Nav_NearFixed(hit.x_mm,hit.y_mm,margin) &&
       !Nav_NearFixed(x,y,margin) &&
       /* the stamped circle of a recorded spot block overhangs the corner it shares with the neighbouring spot. */
       (SpotUndecided(hit)?!TakenSquareInBeam((uint8_t)i,projected_mm):
        !RangeObstacle_KnownDynamic((uint8_t)i,(NavXY){emission_pose.x_mm,emission_pose.y_mm},
                                   emission_pose.yaw_rad,projected_mm)) &&
       !RangeObstacle_KnownAligned((uint8_t)i,(NavXY){emission_pose.x_mm,emission_pose.y_mm},
                                  emission_pose.yaw_rad,mm,margin,map_offset);
 }
 if(projected && conflict_valid && !scanning && nav_run.travel_mm-conflict_travel>=2*OBSTACLE_CONFIRM_MM &&
    hypotf(hit.x_mm-conflict_hit.x_mm,hit.y_mm-conflict_hit.y_mm)<.5f*OBSTACLE_SAME_BLOCK_MM)
  conflict_valid=0; /* seen again from elsewhere: the new surface is real */
 /* a spot block is known contest geometry: record it wherever it is seen. */
 if(near)near=OnRoute(hit)||SpotUndecided(hit);
 uint8_t same_block=0;
 for(unsigned k=0;near&&k<hit_count&&!same_block;++k)
  same_block=hypotf(hits[k].x_mm-hit.x_mm,hits[k].y_mm-hit.y_mm)<OBSTACLE_SAME_BLOCK_MM;
 if(block_locked && !scanning && !same_block){
  /* The random block is already mapped: nothing away from it is recorded. */
  if(near && (i==1||i==2) && mm<=OBSTACLE_DANGER_MM){
   /* stop now, then judge it at rest like any first sighting. */
   Stop();confirm_range_mm=OBSTACLE_DANGER_MM;
   BeginConfirm(i,hit);
  }
  return;
 }
 if(!scanning&&!block_locked){
  if(!near||NearFixedPoint(hit,mm)||SpotTaken(hit)){
   ApproachClear(bit);return;
  }
  /* A lone good-status sample may be noise. */
  if(mm<=shot_stop_mm){
   confirm_range_mm=shot_danger_mm;BeginConfirm(i,hit);return;
  }
  uint8_t consistent=(approach_mask&bit)&&
      HAL_GetTick()-first_hit_ms[i]<=OBSTACLE_MOVING_CONFIRM_MS&&
      hypotf(previous_hit[i].x_mm-hit.x_mm,previous_hit[i].y_mm-hit.y_mm)<=OBSTACLE_CONFIRM_MM+hit.radius_mm;
  /* far echoes of a spot block are sparse. */
  int spot=UndecidedSpot(hit);
  if(spot>=0){
   uint32_t now=HAL_GetTick();
   if((spot_sighted&(1U<<spot))&&now-spot_sighted_ms[spot]<=NAV_RUN_SPOT_CONFIRM_MS)consistent=1;
   else{spot_sighted|=(uint8_t)(1U<<spot);spot_sighted_ms[spot]=now;}
  }
  if(!consistent){
   approach_mask|=bit;approach_mm[i]=mm;previous_hit[i]=hit;first_hit_ms[i]=HAL_GetTick();
   pending_recheck=(int)i;return;
  }
  ApproachClear(bit);
  if(driving&&!follower.aligning)AcceptMovingHit(i,hit);
  else{nav_run.confidence_samples=2;Accept(i,hit);}
  return;
 }
 float mark_range=OBSTACLE_DANGER_MM;
 if(near && !scanning){
  uint8_t same_surface=(approach_mask&bit) && approach_mm[i] &&
      hypotf(previous_hit[i].x_mm-hit.x_mm,previous_hit[i].y_mm-hit.y_mm)<=OBSTACLE_CONFIRM_MM+hit.radius_mm;
  if(!same_surface){
   first_hit_ms[i]=HAL_GetTick();
   if(pending_recheck<0&&HAL_GetTick()-last_recheck>=OBSTACLE_RECHECK_INTERVAL_MS)
    pending_recheck=(int)i;
   approach_mm[i]=mm;previous_hit[i]=hit;
   approach_axle[i]=(NavXY){emission_pose.x_mm,emission_pose.y_mm};
  }else{
   /* Since the first sighting the hit stayed put and the range closed by most of the distance driven, as for a surface that stands still. */
   float driven=hypotf(emission_pose.x_mm-approach_axle[i].x_mm,emission_pose.y_mm-approach_axle[i].y_mm);
   float shift=hypotf(previous_hit[i].x_mm-hit.x_mm,previous_hit[i].y_mm-hit.y_mm);
   if(driven>=OBSTACLE_STOP_MIN_TRAVEL_MM && shift<=OBSTACLE_CONFIRM_MM &&
      (float)approach_mm[i]-(float)mm>=OBSTACLE_STOP_CLOSURE_RATIO*driven){
    mark_range=shot_stop_mm;
   }
  }
  if(same_surface && approach_mm[i]>=mm+OBSTACLE_APPROACH_CLOSURE_MM){
   /* The surface stayed in one place while its range closed by at least OBSTACLE_APPROACH_CLOSURE_MM. */
   mark_range=fmaxf(mark_range,mm+OBSTACLE_CONFIRM_MM);
  }
  approach_mask|=bit;approach_clear_once&=(uint8_t)~bit;
 }else if(!near)ApproachClear(bit);
 if(!near || mm>(scanning?confirm_range_mm:mark_range)){
  if(!scanning)return;
  nav_run.confidence_samples=0;
  /* Two fresh stationary shots without the surface: the first was noise. */
  if(++confirm_clear>=2)ClearConfirmed(i);
  return;
 }
 if(!scanning){
  confirm_range_mm=mark_range;
  BeginConfirm(i,hit);
  return;
 }
 RangeObstacle first=previous_hit[i];
 float separation=hypotf(hit.x_mm-first.x_mm,hit.y_mm-first.y_mm);
 /* One valid echo at rest that agrees with the sighting made while driving is enough. */
 if(separation>OBSTACLE_CONFIRM_MM){
  nav_run.range_warning_mask|=bit;previous_hit[i]=hit;confirm_clear=0;
  if(++confirm_attempts>OBSTACLE_RANGE_RETRIES)ConfirmFailed();
  return;
 }
 const float gain=.5f; /* two stationary measurements have equal variance */
 RangeObstacle confirmed={
  .x_mm=first.x_mm+gain*(hit.x_mm-first.x_mm),
  .y_mm=first.y_mm+gain*(hit.y_mm-first.y_mm),
  .radius_mm=fmaxf(first.radius_mm+gain*separation,hit.radius_mm+(1.0f-gain)*separation)
 };
 if(NearFixedPoint(confirmed,mm)||(!block_locked&&SpotTaken(confirmed))){nav_run.confidence_samples=0;ClearConfirmed(i);return;}
 nav_run.confidence_samples=1; /* samples at rest that confirmed it */
 if(block_locked && !SameBlock(confirmed)){
  if(conflict_valid)LockedConflict(i,confirmed); /* ambiguous: stops */
  else if(resumed_valid&&i==resumed_sensor&&nav_run.travel_mm-resumed_travel<OBSTACLE_FLICKER_TRAVEL_MM&&
          hypotf(confirmed.x_mm-resumed_hit.x_mm,confirmed.y_mm-resumed_hit.y_mm)<OBSTACLE_FLICKER_MM){
   /* The same surface again right after it was waited out, the car has not moved: a flickering echo. */
   resumed_valid=0;nav_run.confidence_samples=0;Distrust(i,NAV_AVOID_NOISY);
  }else BeginWait(i,confirmed);
  return;
 }
 Accept(i,confirmed);
}
/* Grid cell reachable from a real position by a swept-clear straight segment. */
static uint8_t ConnectCell(NavXY p,NavCell *cell){
 int cx=(int)floorf(p.x_mm/NAV_CELL_MM),cy=(int)floorf(p.y_mm/NAV_CELL_MM);
 if(p.y_mm<NAV_CLEARANCE_MM){
  /* Below the grid, inside one of the two open gates. */
  if(p.x_mm<NAV_EXIT_OPEN_X0_MM)cx=NAV_START_CELL_X;
  cy=5;
 }
 float best=1e20f;
 for(int ring=0;ring<=3;ring+=3){
  for(int y=cy-ring;y<=cy+ring;++y)for(int x=cx-ring;x<=cx+ring;++x){
   if(Nav_IsBlocked(x,y))continue;
   float qx=(x+.5f)*NAV_CELL_MM,qy=(y+.5f)*NAV_CELL_MM;
   float d=(qx-p.x_mm)*(qx-p.x_mm)+(qy-p.y_mm)*(qy-p.y_mm);
   if(d>=best||!Nav_SegmentClear(p.x_mm,p.y_mm,qx,qy,NAV_CLEARANCE_MM))continue;
   best=d;*cell=(NavCell){(uint8_t)x,(uint8_t)y};
  }
  if(best<1e19f)return ring?2:1;
 }
 return 0;
}
/* Contest rule: 100 mm random blocks on known spots. */
static uint8_t Forget(void){
 if(conflict_valid||forgets>=OBSTACLE_FORGET_LIMIT||hit_count<2)return 0;
 RangeObstacle last=hits[hit_count-1];unsigned keep=0;
 for(unsigned k=0;k<hit_count;++k)
  if(hit_spot[k]||hypotf(hits[k].x_mm-last.x_mm,hits[k].y_mm-last.y_mm)<OBSTACLE_SAME_BLOCK_MM){
   hits[keep]=hits[k];hit_spot[keep++]=hit_spot[k];
  }
 if(keep==hit_count)return 0;
 hit_count=(uint8_t)keep;++forgets;
 Nav_ClearDynamic();
 for(unsigned k=0;k<keep;++k)StampBlock(hits[k],hit_spot[k]);
 return 1;
}
/* Only discard extra spread from merged observations, retaining the minimum planning footprint even when the first route attempt fails. */
static uint8_t Tighten(void){
 if(tight||!hit_count)return 0;
 uint8_t extra=0;
 for(unsigned k=0;k<hit_count;++k)if(!hit_spot[k]&&hits[k].radius_mm>OBSTACLE_MODEL_RADIUS_MM)extra=1;
 if(!extra)return 0;
 tight=1;Nav_ClearDynamic();
 for(unsigned k=0;k<hit_count;++k)StampBlock(hits[k],hit_spot[k]);
 return 1;
}
/* Back along the way just driven. */
static uint8_t BackUp(void){
 if(backs>=OBSTACLE_BACK_LIMIT){retreat_refused=2;return 0;}
 FollowPose p=nav_run.pose;float c=cosf(p.yaw_rad),s=sinf(p.yaw_rad);
 /* The whole retreat must be free on the printed map. */
 float rx=p.x_mm-OBSTACLE_BACK_MM*c,ry=p.y_mm-OBSTACLE_BACK_MM*s;
 float checked=Nav_SegmentClear(p.x_mm,p.y_mm,p.x_mm,p.y_mm,OBSTACLE_BACK_CLEARANCE_MM)?0.0f:.5f*OBSTACLE_BACK_MM;
 if(!Nav_SegmentClearFixed(p.x_mm,p.y_mm,rx,ry,OBSTACLE_BACK_CLEARANCE_MM)||
    !Nav_SegmentClear(p.x_mm-checked*c,p.y_mm-checked*s,rx,ry,OBSTACLE_BACK_CLEARANCE_MM)){retreat_refused=1;return 0;}
 ++backs;backing=1;nav_run.avoid_stage=NAV_AVOID_BACKING;back_from=p;confirm_started=quiet_since=HAL_GetTick();
 ResetControllers();NavRun_ReportEnd();nav_run.phase=NAV_RUN_SCANNING;
 return 1;
}
/* Planning keeps failing: give up on what the sensors added to the map. */
static void DropObstacles(void){
 Nav_ClearDynamic();
 hit_count=forgets=tight=block_locked=conflict_valid=wait_clear=approach_mask=0;
 nav_run.spot_taken=nav_run.spot_free=nav_run.blocks_found=0;
 outer_finish_required=0;pending_recheck=-1;
 stamp_epoch=Nav_RouteEpoch();route_dirty=1;
 if(stuck_retries>=NAV_RUN_STUCK_IGNORE){muted=0x0F;nav_run.range_warning_mask=0x0F;}
 nav_run.warning_flags|=128;
}
static void RetryNavigation(uint8_t result,uint8_t stage){
 Stop();NavRun_ReportEnd();
 if(stuck_retries<255)++stuck_retries;
 if(stuck_retries>=NAV_RUN_STUCK_FORGET)DropObstacles();
 following_partial=escape_active=0;replan_begin=2;
 replan_waiting=1;replan_retry_at=HAL_GetTick()+NAV_RUN_REPLAN_RETRY_MS;
 nav_run.replan_result=result;nav_run.avoid_stage=stage;
 nav_run.error=NAV_RUN_OK;nav_run.warning_flags|=16;nav_run.phase=NAV_RUN_REPLANNING;
}
static void ReplanFailed(uint8_t result,uint8_t stage){
 uint8_t pose=stage==NAV_AVOID_POSE_UNSAFE||stage==NAV_AVOID_START_BLOCKED;
 retreat_refused=0;
 if(enabled && !watchdog){
  nav_run.avoid_stage=stage;
  if(pose && BackUp())return;
  if(Forget()||Tighten()){replan_begin=2;nav_run.avoid_stage=NAV_AVOID_PLANNING;return;}
  if(!pose && BackUp())return;
  /* Report why this recovery attempt ended before retrying O navigation. */
  if(retreat_refused==2)stage=NAV_AVOID_RECOVERY_EXHAUSTED;
  else if(retreat_refused==1&&pose)stage=NAV_AVOID_RETREAT_BLOCKED;
 }
 if(nav_run.obstacle_mode&&enabled&&!watchdog){RetryNavigation(result,stage);return;}
 nav_run.replan_result=result;nav_run.avoid_stage=stage;
 nav_run.warning_flags|=16;Fault(NAV_RUN_MAP_ERROR);
}
/* Plan on from a partial route's end. */
static uint8_t PartialContinue(void){
 if(!enabled||watchdog||!nav_run.obstacle_mode||partial_legs>=OBSTACLE_PARTIAL_LEGS)return 0;
 if(partial_valid&&partial_end.x==reachable_end.x&&partial_end.y==reachable_end.y)return 0;
 partial_end=reachable_end;partial_valid=1;++partial_legs;
 Stop();NavRun_ReportEnd(); /* pose from the encoders at rest, then plan with the map as it is now */
 following_partial=0;replan_begin=2;
 nav_run.replan_result=1;nav_run.avoid_stage=NAV_AVOID_PLANNING;nav_run.phase=NAV_RUN_REPLANNING;
 return 1;
}
static void ResumeRoute(uint8_t result,uint8_t stage){
 nav_run.replan_result=result;nav_run.avoid_stage=stage;
 /* STOP or an expired lease during planning wins; never resume. */
 if(!enabled)return;
 NavRun_ReportEnd();ResumeAfterScan();
}
/* One A* search or one curve per call, motors off: telemetry, STOP and the lease are serviced in between. */
static void NextCandidate(unsigned next,float length){
 replan_s+=OBSTACLE_REJOIN_STEP_MM;
 if(next==NAV_ROUTE_GUIDES)replan_s=INFINITY; /* the goal itself is last */
 else if(replan_s>length)replan_s=length;
}
static void FollowReplan(NavXY destination,uint16_t count,uint8_t stage){
 nav_run.rejoin_x_mm=(int32_t)lroundf(destination.x_mm);
 nav_run.rejoin_y_mm=(int32_t)lroundf(destination.y_mm);
 ++nav_run.replans;follower.warning_only=follower.run_on=1;
 nav_run.length=count;nav_run.waypoint=0;follower.finish_sprint=escape_active||!following_partial;
 ResumeRoute(2,stage);
}
/* The car is a few mm inside the planning clearance. */
static uint8_t LeaveMargin(NavXY *start){
 NavXY p=*start;
 if(!Nav_SegmentClear(p.x_mm,p.y_mm,p.x_mm,p.y_mm,NAV_RUN_START_CLEARANCE_MM))return 0;
 for(float d=NAV_RUN_START_EXIT_STEP_MM;d<=NAV_RUN_START_EXIT_MAX_MM;d+=NAV_RUN_START_EXIT_STEP_MM)
  for(int k=0;k<9;++k){ /* 0, +22.5, -22.5... +90, -90 degrees from the heading */
   float a=nav_run.pose.yaw_rad+(k&1?1:-1)*((k+1)/2)*(ROBOT_PI/8.0f);
   NavXY q={p.x_mm+d*cosf(a),p.y_mm+d*sinf(a)};
   if(!Nav_SegmentClear(q.x_mm,q.y_mm,q.x_mm,q.y_mm,NAV_CLEARANCE_MM)||
      !Nav_SegmentClear(p.x_mm,p.y_mm,q.x_mm,q.y_mm,NAV_RUN_START_CLEARANCE_MM))continue;
   *start=q;return 1;
  }
 return 0;
}
/* Last resort: the nearest point with the full clearance, in any direction. */
static uint8_t AnyExit(NavXY *start){
 NavXY p=*start;
 for(float d=NAV_RUN_START_EXIT_STEP_MM;d<=NAV_RUN_STUCK_EXIT_MAX_MM;d+=NAV_RUN_START_EXIT_STEP_MM)
  for(int k=0;k<16;++k){
   float a=nav_run.pose.yaw_rad+k*(ROBOT_PI/8.0f);
   NavXY q={p.x_mm+d*cosf(a),p.y_mm+d*sinf(a)};
   if(!Nav_SegmentClear(q.x_mm,q.y_mm,q.x_mm,q.y_mm,NAV_CLEARANCE_MM))continue;
   *start=q;return 1;
  }
 return 0;
}
static void Replan(void){
 Stop();
 NavXY start={nav_run.pose.x_mm,nav_run.pose.y_mm};
 uint8_t first_pass=replan_begin!=0;
 uint8_t fresh=replan_begin==1;
 if(replan_begin){
  replan_begin=0;replan_cells=0;endpoint_selected=0;
  lane_failed=0;next_exit_x=NAV_COLS;
  nav_run.avoid_start=nav_run.avoid_blocked=nav_run.avoid_no_path=nav_run.avoid_curve=nav_run.avoid_tried=0;
  nav_run.rejoin_x_mm=nav_run.rejoin_y_mm=0;
  escape_active=escape_exit_ready=following_partial=0;
  route_progress=PathFollow_RouteProject(start,route_progress);
  /* the shortest A* path to any point of the finish line, then the reachable cell nearest the goal. */
  replan_s=INFINITY;exit_failed=0;
 }
 NavCell from,to;
 nav_run.avoid_start=3;
 if(!Nav_SegmentClear(start.x_mm,start.y_mm,start.x_mm,start.y_mm,NAV_CLEARANCE_MM)){
  if(!nav_run.obstacle_mode||(!LeaveMargin(&start)&&
     !(stuck_retries>=NAV_RUN_STUCK_IGNORE&&AnyExit(&start)))){
   nav_run.plan_result=NAV_BLOCKED;ReplanFailed(3,NAV_AVOID_POSE_UNSAFE);return;
  }
  nav_run.warning_flags|=2; /* clearance warning: planned from beside the car */
 }
 uint8_t connection=ConnectCell(start,&from);
 if(!connection){nav_run.plan_result=NAV_BLOCKED;ReplanFailed(3,NAV_AVOID_START_BLOCKED);return;}
 nav_run.avoid_start=connection;
 if(first_pass){
  NavXY finish;
  uint32_t before=HAL_GetTick();
  /* the manual route below (125,85) comes first. */
  uint8_t under=PathFollow_UnderFinish(nav_run_path,start,hits,hit_count,&finish);
  PathOuterResult outer=under?PATH_OUTER_READY:PathFollow_OuterFinish(nav_run_path,start,hits,hit_count,&finish);
  if(under)outer_finish_required=0;
  /* The outer-lane preference holds only until a recovery has failed once. */
  else if(stuck_retries){outer_finish_required=0;if(outer==PATH_OUTER_BLOCKED)outer=PATH_OUTER_NOT_APPLICABLE;}
  else if(outer!=PATH_OUTER_NOT_APPLICABLE)outer_finish_required=1;
  if(outer==PATH_OUTER_BLOCKED||(outer_finish_required&&outer==PATH_OUTER_NOT_APPLICABLE)){
   nav_run.curve_plan_ms+=HAL_GetTick()-before;ReplanFailed(4,NAV_AVOID_CURVE_REJECTED);return;
  }
  if(!outer_finish_required&&fresh&&PathFollow_KeepRoute(&follower,stamp_epoch,1)){
   ResumeRoute(5,NAV_AVOID_KEPT);return;
  }
  uint8_t ready=outer==PATH_OUTER_READY;
  if(!ready)ready=PathFollow_DiagonalFinish(nav_run_path,start,nav_run.pose.yaw_rad,hits,hit_count,&finish);
  if(!ready)ready=PathFollow_QuickFinish(nav_run_path,from,start,&finish);
  if(!ready&&fresh&&PathFollow_EscapeEntry(start,&reachable_end,&escape_entry)&&
     PathFollow_SprintLeg(nav_run_path,from,start,reachable_end,escape_entry)){
   escape_active=following_partial=1;escape_probe=0;finish=escape_entry;ready=1;
  }
  nav_run.curve_plan_ms+=HAL_GetTick()-before;
  if(ready&&PathFollow_BindDetour(&follower)){
   nav_run.plan_result=NAV_OK;FollowReplan(finish,2,following_partial?NAV_AVOID_PARTIAL:NAV_AVOID_TO_GOAL);
   return;
  }
 }
 float length=PathFollow_RouteLength();
 for(;;){
  uint8_t fallback=!isfinite(replan_s);
  if(fallback&&!endpoint_selected&&!exit_failed){
   /* One search seeded from every exit cell. */
   uint16_t n=0;uint32_t t0=HAL_GetTick();
   ++nav_run.avoid_tried;
   nav_run.plan_result=Nav_PlanToExit(from,nav_run_path,NAV_RUN_PATH_CAPACITY,&n);
   nav_run.grid_plan_ms+=HAL_GetTick()-t0;
   if(nav_run.plan_result!=NAV_OK){++nav_run.avoid_no_path;exit_failed=1;return;}
   reachable_end=nav_run_path[n-1];shortest_exit_x=reachable_end.x;endpoint_at_goal=1;endpoint_selected=END_SHORTEST;
   /* Prefer the right side of the selected passage. */
   uint8_t inner=(reachable_end.x+.5f)*NAV_CELL_MM<NAV_LANE_RIGHT_MM;
   NavCell lane=inner?(NavCell){NAV_LANE_CELL_X,NAV_LANE_CELL_Y}:
                      (NavCell){reachable_end.x+1,reachable_end.y};
   float lx=(lane.x+.5f)*NAV_CELL_MM,ly=(lane.y+.5f)*NAV_CELL_MM;
   if(NAV_RUN_PREFER_RIGHT_LANE&&!lane_failed&&start.y_mm>ly&&!Nav_IsBlocked(lane.x,lane.y)&&
      Nav_SegmentClear(lx,ly,lx,NAV_GOAL_Y_MM,NAV_CLEARANCE_MM)){
    reachable_end=lane;endpoint_selected=END_LANE;return;
   }
   if(n==1){nav_run_path[1]=nav_run_path[0];n=2;}
   replan_cells=n;return;
  }
  if(fallback&&!endpoint_selected){
   /* After a reachable exit rejects its curve, try other clear finish columns before settling for a partial route. */
   while(next_exit_x<NAV_COLS){
    uint8_t x=next_exit_x++;
    if(x==shortest_exit_x||!Nav_ExitCell(x,NAV_EXIT_CELL_Y))continue;
    reachable_end=(NavCell){x,NAV_EXIT_CELL_Y};endpoint_at_goal=1;endpoint_selected=END_ALTERNATE;
    return;
   }
   if(!Nav_ReachableEndpoint(from,&reachable_end,&endpoint_at_goal)){
    ReplanFailed(3,NAV_AVOID_NO_PATH);return;
   }
   endpoint_selected=END_NEAREST;
   return;
  }
  unsigned next=NAV_ROUTE_GUIDES;
  NavXY rejoin;
  if(!fallback)rejoin=PathFollow_RouteAt(replan_s,&next);
  else rejoin=(NavXY){(reachable_end.x+.5f)*NAV_CELL_MM,
                      endpoint_at_goal&&endpoint_selected!=END_LANE?NAV_GOAL_Y_MM:(reachable_end.y+.5f)*NAV_CELL_MM};
  uint32_t before;
  if(!replan_cells){
   ++nav_run.avoid_tried;
   if(fallback)to=reachable_end;
   else if(!PathFollow_RouteTailClear(rejoin,next)||!ConnectCell(rejoin,&to)){
    ++nav_run.avoid_blocked;nav_run.plan_result=NAV_BLOCKED;NextCandidate(next,length);continue;
   }
   uint16_t n=0;before=HAL_GetTick();
   nav_run.plan_result=Nav_Plan(from,to,nav_run_path,NAV_RUN_PATH_CAPACITY,&n);
   nav_run.grid_plan_ms+=HAL_GetTick()-before;
   if(nav_run.plan_result!=NAV_OK){
    ++nav_run.avoid_no_path;
    if(endpoint_selected==END_LANE){endpoint_selected=0;lane_failed=1;return;} /* plain exit */
    if(endpoint_selected==END_ALTERNATE){endpoint_selected=0;return;}
    if(fallback)ReplanFailed(3,NAV_AVOID_NO_PATH);else NextCandidate(next,length);
    return;
   }
   if(n==1){nav_run_path[1]=nav_run_path[0];n=2;}
   replan_cells=n;return;
  }
  uint16_t n=replan_cells;replan_cells=0;
  /* A partial route has no proven continuation to the finish. */
  if(fallback&&!endpoint_at_goal){
   for(unsigned i=0;i<n;++i){
    if((nav_run_path[i].x+.5f)*NAV_CELL_MM<start.x_mm-OBSTACLE_BACK_MM){
     ReplanFailed(3,NAV_AVOID_NO_PATH);return;
    }
   }
  }
  before=HAL_GetTick();
  uint8_t lane=endpoint_selected==END_LANE;
  uint8_t built=(lane?PathFollow_BuildLane(nav_run_path,n,start,rejoin):
                 PathFollow_BuildRejoin(nav_run_path,n,start,rejoin,next))>=2&&PathFollow_BindDetour(&follower);
  nav_run.curve_plan_ms+=HAL_GetTick()-before;
  if(!fallback)NextCandidate(next,length);
  if(!built){
   ++nav_run.avoid_curve;
   /* The finish-line path could not be smoothed: try the nearest-goal endpoint. */
   if(lane){endpoint_selected=0;lane_failed=1;return;} /* plain exit */
   if(endpoint_selected==END_SHORTEST){endpoint_selected=0;exit_failed=1;next_exit_x=0;return;}
   if(endpoint_selected==END_ALTERNATE){endpoint_selected=0;return;}
   if(fallback)ReplanFailed(4,NAV_AVOID_CURVE_REJECTED);
   return;
  }
  following_partial=fallback&&!endpoint_at_goal;
  if(lane)rejoin.y_mm=NAV_GOAL_Y_MM; /* report where it crosses the finish */
  FollowReplan(rejoin,n,following_partial?NAV_AVOID_PARTIAL:next==NAV_ROUTE_GUIDES?NAV_AVOID_TO_GOAL:NAV_AVOID_REJOINED);
  return;
 }
}
void NavRun_Task(void){
 if(!enabled||!nav_run.ready)return;
 if(watchdog){Fault(NAV_RUN_LOOP_TIMEOUT);return;}
 if(nav_run.phase==NAV_RUN_FAULT||nav_run.phase==NAV_RUN_DONE){Stop();return;}
 if(nav_run.obstacle_mode && (!vl53_test[1].ready || (muted&2U)) &&
                             (!vl53_test[2].ready || (muted&4U))){
  nav_run.range_warning_mask|=6U;
  for(unsigned i=0;i<4;++i)if(!vl53_test[i].ready)nav_run.range_warning_mask|=(uint8_t)(1U<<i);
  /* warning only: no stop without forward sensors */
 }
 if(NavRun_Planning()&&VL53_ActiveShot()>=0)return; /* let the shot finish first */
 if(restore_pending){RestoreRoute();return;}
 if(nav_run.phase==NAV_RUN_REPLANNING){
  if(replan_waiting){
   if((int32_t)(HAL_GetTick()-replan_retry_at)<0)return;
   replan_waiting=0;NavRun_ReportEnd();
  }
  Replan();return;
 }
 uint32_t now=HAL_GetTick(),elapsed=now-last_step;
 if(elapsed<(nav_run.phase==NAV_RUN_CALIBRATING?NAV_RUN_CAL_PERIOD_MS:20U))return;
 if(elapsed>100){Fault(NAV_RUN_LOOP_TIMEOUT);return;}
 last_step=now;float dt=elapsed/1000.0f,dl,dr,da;Encoders(&dl,&dr,&da);
 if(!ReadImu()){
  /* No driving on stale gyro. */
  Stop();PoseStep(dl,dr,da);
  if(nav_run.imu_reason==2 && nav_run.imu_retries<3){
   ++nav_run.imu_retries;
   uint8_t recovered=ReadImu();
   float cl,cr,ca;Encoders(&cl,&cr,&ca);PoseStep(cl,cr,ca);
   last_step=HAL_GetTick();gyro_seeded=0;ResetControllers();filtered_l=filtered_r=0;
   if(nav_run.phase==NAV_RUN_CALIBRATING){nav_run.calibration_samples=0;bias_mean=bias_m2=0;}
   if(recovered&&!watchdog)return; /* Next loop needs another fresh sample. */
  }
  Fault(NAV_RUN_IMU_ERROR);return;
 }
 if(nav_run.phase==NAV_RUN_CALIBRATING){
  /* One second to settle, then 200 stationary samples. */
  /* Moved, or no quiet window in 21 s: start over, motors off. */
  if(now-cal_started>=21000||fabsf(odo.left_mm)>.5f||fabsf(odo.right_mm)>.5f){
   (void)Odometry_Reset(&odo,(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),(uint16_t)__HAL_TIM_GET_COUNTER(&htim4));
   nav_run.calibration_samples=0;++nav_run.calibration_rejected;bias_mean=bias_m2=0;cal_started=now;return;
  }
  if(now-cal_started<1000)return;
  float ax=mpu_test.ax_g,ay=mpu_test.ay_g,az=mpu_test.az_g;
  float g2=ax*ax+ay*ay+az*az;
  if(!isfinite(g2)||g2<.81f||g2>1.21f||fabsf(az)<.85f||
     !isfinite(mpu_test.gx_dps)||!isfinite(mpu_test.gy_dps)||
     fabsf(mpu_test.gx_dps)>5||fabsf(mpu_test.gy_dps)>5||fabsf(mpu_test.gz_dps)>5){
   nav_run.calibration_samples=0;++nav_run.calibration_rejected;bias_mean=bias_m2=0;return;
  }
  /* Welford variance avoids cancellation in sum(z*z)-mean*mean. */
  float z=mpu_test.gz_dps,delta=z-bias_mean;
  ++nav_run.calibration_samples;bias_mean+=delta/nav_run.calibration_samples;
  bias_m2+=delta*(z-bias_mean);
  if(nav_run.calibration_samples>=200){
   nav_run.gyro_noise_dps=sqrtf(fmaxf(0,bias_m2/199));
   if(nav_run.gyro_noise_dps>1.5f){nav_run.calibration_samples=0;++nav_run.calibration_rejected;bias_mean=bias_m2=0;return;}
   nav_run.gyro_bias_dps=bias_mean;yaw_sign=az>0?1:-1;
   nav_run.phase=NAV_RUN_TRACKING;started=progress_tick=HAL_GetTick();
   NavTrace_Begin(started,tuning_gains,tuning_speed);CaptureTrace(1);
   gyro_tick=HAL_GetTick();previous_gyro=(z-bias_mean)*yaw_sign*ROBOT_PI/180;gyro_seeded=1;
  }return;
 }
 float gyro=(mpu_test.gz_dps-nav_run.gyro_bias_dps)*yaw_sign*ROBOT_PI/180;
 uint32_t stamp=HAL_GetTick();float angle=da;
 if(gyro_seeded){
  uint32_t gyro_dt=stamp-gyro_tick;
  if(gyro_dt>100){Fault(NAV_RUN_LOOP_TIMEOUT);return;}
  angle=(previous_gyro+gyro)*.5f*(gyro_dt/1000.0f);
 }
 previous_gyro=gyro;gyro_tick=stamp;gyro_seeded=1;
 nav_run.step_left_mm=dl;nav_run.step_right_mm=dr;
 nav_run.step_encoder_rad=da;nav_run.step_gyro_rad=angle;nav_run.step_ms=elapsed;
 uint8_t encoder_reason=(fabsf(dl)>20||fabsf(dr)>20)?1:fabsf(da)>1?2:
     fabsf(angle-da)>.15f?((angle*da<0&&fabsf(angle)>.01f&&fabsf(da)>.01f)?3:4):0;
 if(encoder_reason){
  nav_run.encoder_reason=encoder_reason;
  nav_run.fault_left_duty=nav_run.left_duty;nav_run.fault_right_duty=nav_run.right_duty;
  nav_run.warning_flags|=8;
 }
 /* One glitch only warns. */
 yaw_gap=yaw_gap*(1-dt)+fmaxf(-.1f,fminf(.1f,remainderf(angle-da,2*ROBOT_PI)));
 if(fabsf(yaw_gap)>.6f){
  nav_run.encoder_reason=6;nav_run.warning_flags|=8;
 }
 /* Heading is gyro only: mixing in encoder yaw leaks any wheel-scale error into the pose (2.7 deg by the end of a route). */
 PoseStep(dl,dr,angle);
 filtered_l=.7f*filtered_l+.3f*dl/dt;filtered_r=.7f*filtered_r+.3f*dr/dt;
 nav_run.left_speed=filtered_l;nav_run.right_speed=filtered_r;
 if(nav_run.phase==NAV_RUN_TRACKING)NoteStall(nav_run.left_target,nav_run.right_target,elapsed);
 if(nav_run.phase==NAV_RUN_SCANNING){
  /* Motors stay off; only pose integration runs while a surface is confirmed. */
  progress_tick=now;
  if(fabsf(dl)+fabsf(dr)>.5f)quiet_since=now;
  if(backing==2){BackSettle(now);return;}
  if(backing){BackStep(now,elapsed,dt);return;}
  Stop();
  if(now-confirm_started>OBSTACLE_SETTLE_TIMEOUT_MS){if(wait_clear)WaitExpired();else ConfirmFailed();}
  return;
 }
 if(NAV_RUN_TRAVEL_LIMIT_MM>0&&nav_run.travel_mm>=NAV_RUN_TRAVEL_LIMIT_MM){Stop();nav_run.phase=NAV_RUN_DONE;nav_run.error=NAV_RUN_LIMIT;return;}
 if(NAV_RUN_TIME_LIMIT_MS&&now-started>NAV_RUN_TIME_LIMIT_MS){Fault(NAV_RUN_TIMEOUT);return;}
 if(nav_run.travel_mm-progress>=1){progress=nav_run.travel_mm;progress_tick=now;}
 nav_run.stalled_warning=(uint8_t)(now-progress_tick>3000);
 if(!NavRun_WantsScan()){
  active_shot=-1;nav_run.range_warning_mask=0;
 }else{
  for(unsigned i=0;i<4;++i)if(!vl53_test[i].ready)nav_run.range_warning_mask|=(uint8_t)(1U<<i);
 }
 if(nav_run.waypoint!=follower.index){
  nav_run.waypoint=(uint16_t)follower.index;
 }
 FollowPose p=nav_run.pose;uint8_t was_aligning=follower.aligning;
 PathFollow_ObserveWheels(&follower,filtered_l,filtered_r);
 PathFollow_ObserveYawRate(&follower,fabsf(mpu_test.gz_dps)<MPU_GYRO_CLIP_DPS?gyro:NAN);
 PathFollow_SetFastZone(fast_zone_enabled && nav_run.obstacle_mode);
 uint16_t cruise=tuning_speed;
 if(!nav_run.obstacle_mode && p.x_mm>=SURVEY_CHECK_X0_MM && cruise>SURVEY_CHECK_CRUISE_MM_S)cruise=SURVEY_CHECK_CRUISE_MM_S;
 PathFollow_StepTimed(&follower,nav_run_path,nav_run.length,p,cruise,dt);
 nav_run.tracking_error_mm=follower.tracking_error_mm;
 nav_run.heading_error_rad=follower.heading_error_rad;nav_run.speed_scale=follower.speed_scale;
 if(follower.warning){
  nav_run.follow_reason=follower.warning;
  nav_run.warning_flags|=follower.warning==3?1:follower.warning==4?2:4;
 }
 if(follower.fault){
  nav_run.follow_reason=follower.fault;
  if(nav_run.obstacle_mode){RetryNavigation(4,NAV_AVOID_CURVE_REJECTED);return;}
  Fault(NAV_RUN_TRACK_ERROR);return;
 }
 /* At a planned turn/forward transition reset both together. */
 if(was_aligning!=follower.aligning)ResetControllers();
 nav_run.left_target=follower.left_mm_s;nav_run.right_target=follower.right_mm_s;
 if(follower.done){
  nav_run.waypoint=nav_run.length;
  if(following_partial){
   if(escape_active){
    Stop();escape_active=0;
    NavXY here={p.x_mm,p.y_mm};
    if(escape_exit_ready){
     NavCell end={(uint8_t)(escape_finish.x_mm/NAV_CELL_MM),NAV_EXIT_CELL_Y};
     if(PathFollow_SprintLeg(nav_run_path,reachable_end,here,end,escape_finish)&&PathFollow_BindDetour(&follower)){
      following_partial=0;FollowReplan(escape_finish,2,NAV_AVOID_TO_GOAL);return;
     }
    }
   }
   if(PartialContinue())return;
   RetryNavigation(3,NAV_AVOID_PARTIAL_END);return;
  }
  CaptureTrace(1);NavTrace_End(1,0);Stop();nav_run.phase=NAV_RUN_DONE;if(!nav_run.obstacle_mode)SurveyFinish();return;
 }
 /* Wheel PID regulates a powered turn continuously. */
 /* One shared forward acceleration. */
 float ref_accel=WheelPID_Clamp(follower.accel_state,-1500,1500);previous_speed=follower.speed_mm_s;
 float l=WheelStep(0,follower.left_mm_s,filtered_l,dt,ref_accel);
 float r=WheelStep(1,follower.right_mm_s,filtered_r,dt,ref_accel);
 ApplyWheels(l,r);
 if(escape_active&&driving&&follower.left_mm_s>0&&follower.right_mm_s>0&&!escape_exit_ready&&
    escape_probe<2*(NAV_COLS-NAV_EXIT_OPEN_X0_MM/NAV_CELL_MM))
  escape_exit_ready=PathFollow_ExitProbe(escape_entry,escape_probe++,&escape_finish);
 CaptureTrace(0);
}
