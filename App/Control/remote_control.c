#include "remote_private.h"

volatile RemoteControlState remote_control;
uint8_t remote_applied;
uint8_t remote_applied_duty;
uint32_t remote_last_report;
uint32_t remote_neutral_since;
uint8_t remote_waiting_neutral;
uint16_t remote_straight_left_previous;
uint16_t remote_straight_right_previous;
float remote_straight_left_mm;
float remote_straight_right_mm;
uint32_t remote_straight_tick;
uint32_t remote_left_progress_tick;
uint32_t remote_right_progress_tick;
uint32_t remote_last_pid_report;
float remote_left_progress;
float remote_right_progress;
float remote_speed_target;
WheelPID remote_wheel_pid[2];
SpeedGuard remote_speed_guard;

/* Button route. Gains 0.2/0.2 are those of all six recorded runs to the goal. */
#define LOCAL_CURVE_MM_S 65535U /* PATH_LIMIT_CURVE_MAX */
#define LOCAL_ACCEL_MM_S2 1500U /* PATH_LIMIT_ACCEL_MAX; also the braking rate the speed profile assumes */
#define LOCAL_CRUISE_MM_S 65535U /* PATH_STRAIGHT_MAX_MM_S */
static const volatile uint32_t local_gains[6]={200000,200000,0,200000,200000,0};
uint8_t RemoteControl_IdleRangeScan(void)
{
    return remote_control.ready && remote_control.mode==0 && !remote_auto_requested &&
           remote_control.command=='S' && remote_applied=='S' &&
           !motor_ident.requested && motor_ident.state!=1 && motor_ident.state!=2;
}

void RemoteControl_Task(void)
{
    if (!remote_control.ready) return;
    uint8_t pwm_scan = remote_control.manual_pwm && !remote_auto_requested &&
        !motor_ident.requested && motor_ident.state!=1 && Remote_Motion(remote_control.command);
    NavRun_TraceTask();NavTrace_Service();
    if(remote_endpoint_brake_until){
        if(Remote_Motion(remote_control.command)||remote_auto_requested||motor_ident.requested||motor_ident.state==1){
            remote_endpoint_brake_until=0;remote_control.brake_active=0;
        }
        else if((int32_t)(HAL_GetTick()-remote_endpoint_brake_until)>=0){
            remote_trial_full_brake=1;
            remote_control.brake_active=0;
            N20_Test_Stop();remote_endpoint_brake_until=0;
        }
    }
    if(remote_run_command&&(remote_control.command!=remote_run_command||!remote_control.pid_active))Remote_RunFinish();
    if(remote_tuning_ready) {
        uint32_t irq=__get_PRIMASK();__disable_irq();
        uint8_t gains_changed=0;
        uint8_t target_changed=remote_control.target_mm_s!=remote_tuning_pending[7];
        for(unsigned i=0;i<6;++i){
            uint32_t value=remote_tuning_pending[i+1]*(REMOTE_GAIN_SCALE/remote_tuning_pending_scale);
            if(value!=remote_control.pid_gains[i])gains_changed=1;
            remote_control.pid_gains[i]=value;
        }
        remote_control.target_mm_s=(uint16_t)remote_tuning_pending[7];
        remote_control.pid_seq=remote_tuning_pending[0];remote_tuning_ready=0;
        __set_PRIMASK(irq);
        if(remote_speed_trace_active&&(gains_changed||target_changed))remote_speed_trace_changed=1;
        if(gains_changed){
            remote_wheel_pid[0]=(WheelPID){.previous_speed=remote_control.left_mm_s,.output=fabsf(remote_control.left_pwm_percent)};
            remote_wheel_pid[1]=(WheelPID){.previous_speed=remote_control.right_mm_s,.output=fabsf(remote_control.right_pwm_percent)};
        }
    }
    if (remote_rx_fault) {
        MotorIdent_Stop(7);
        remote_tuning_active=remote_tuning_ready=0;
        N20_Test_Stop(); Remote_CancelAuto(); remote_applied='S'; remote_control.command='S';
        HAL_UART_AbortReceive(&huart1);
        __HAL_UART_CLEAR_OREFLAG(&huart1);
        remote_rx_fault = HAL_UART_Receive_IT(&huart1, &remote_rx_byte, 1) != HAL_OK;
        if (remote_rx_fault) return;
    }
    RemoteControl_WatchdogTick();
    if(remote_speed_trace_requested&&!remote_speed_trace_pending&&remote_control.pid_active&&
       (remote_control.command=='F'||remote_control.command=='B'))
        Remote_SpeedTraceBegin(remote_control.command,0,remote_straight_tick,remote_speed_trace_requested_limit);
    if(remote_endpoint_brake_until&&remote_control.trial_state==2&&remote_control.command=='S'){
        Remote_RunFinish(); /* Preserve braking rather than falling into coast/stop. */
        if(HAL_GetTick()-remote_last_pid_report>=250U){remote_last_pid_report=HAL_GetTick();Telemetry_SendPidFrame();}
        return;
    }
    if(motor_ident.requested||motor_ident.state==1) {
        MotorIdent_Task();remote_applied='S';remote_neutral_since=HAL_GetTick();
        if(HAL_GetTick()-remote_last_pid_report>=250U){remote_last_pid_report=HAL_GetTick();Telemetry_SendPidFrame();}
        return;
    }
    MotorIdent_Task(); /* Finish driver shutdown after an interrupt abort. */
    if(motor_ident.state==2){Telemetry_SendIdentFrame();return;}
    if(remote_run_command&&!remote_control.pid_active)Remote_RunFinish();
    if(remote_auto_requested) {
        if(!remote_auto_applied || remote_auto_restart) {
            N20_Test_Stop(); remote_applied='S'; remote_waiting_neutral=0;
            uint8_t requested=remote_auto_requested;
            if(requested>=3&&requested<=5)MotionCheck_Prepare(requested-3);else if(requested==2||requested==6){NavRun_SetObstacleMode(requested==6);NavRun_SetLimits(remote_local_route?LOCAL_CURVE_MM_S:remote_control.limit_curve,remote_local_route?LOCAL_ACCEL_MM_S2:remote_control.limit_accel);NavRun_Prepare();}else Avoid_Test_Prepare();
            uint32_t irq=__get_PRIMASK(); __disable_irq();
            if(remote_auto_requested==requested && (remote_local_route || HAL_GetTick()-remote_last_motion<REMOTE_TIMEOUT_MS)) {
                remote_auto_applied=1; remote_auto_restart=0; remote_control.mode=requested==6?2:requested>=3?3:requested;
                if(requested>=3&&requested<=5)MotionCheck_Enable(1);else if(requested==2||requested==6)NavRun_Enable(1);else Avoid_Test_Enable(1);
            }
            __set_PRIMASK(irq);
        }
        if(remote_auto_requested && remote_auto_applied){
            if(remote_control.mode==3)MotionCheck_Task();
            else if(remote_control.mode==2){NavRun_Configure(remote_local_route&&!remote_control.pid_seq?local_gains:remote_control.pid_gains,remote_local_route?LOCAL_CRUISE_MM_S:remote_control.target_mm_s);NavRun_Task();}
            else Avoid_Test_Task();
        }
        uint8_t report=remote_control.mode==2&&(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT)&&Telemetry_SendSurvey();
        if(remote_control.mode==2&&!report){
            if(Telemetry_NavigationNeedsConfig()){
                if(HAL_GetTick()-remote_last_pid_report>=250U){remote_last_pid_report=HAL_GetTick();Telemetry_SendPidFrame();}
            }else Telemetry_SendNavigationFrame();
        }
        if(remote_control.mode!=2&&HAL_GetTick()-remote_last_report>=750U) {
            remote_last_report=HAL_GetTick();
            /* Interrupt TX preserves IMU/control cadence during A* tracking. */
            if(remote_control.mode==1){N20_Test_Stop();MPU_Test_Task();}
            IR_Test_Task();Telemetry_SendFrame();
        }
        return;
    }
    if(remote_auto_applied) {
        Avoid_Test_Enable(0); NavRun_Enable(0); MotionCheck_Enable(0); N20_Test_Stop(); remote_auto_applied=0;
        remote_applied='S'; remote_neutral_since=HAL_GetTick();
    }
    remote_control.mode=0;
    uint8_t cmd=remote_control.command, duty=remote_control.duty;
    if(remote_turn_active && HAL_GetTick()-remote_turn_imu_tick>=10U) {
        HAL_StatusTypeDef status=MPU_Test_ReadNow(5U);
        uint32_t now=HAL_GetTick(), dt=now-remote_turn_imu_tick;
        float rate=mpu_test.gz_dps-remote_turn_bias;
        uint8_t fault=status!=HAL_OK || !mpu_test.valid || !isfinite(rate) ||
            fabsf(rate)>=MPU_GYRO_CLIP_DPS || dt>50U;
        if(!fault) {
            remote_turn_yaw+=(remote_turn_previous_rate+rate)*0.5f*(dt/1000.0f);
            remote_turn_previous_rate=rate; remote_turn_imu_tick=now;
            remote_control.turn_deg=remote_turn_yaw;
        }
        uint32_t irq=__get_PRIMASK(); __disable_irq();
        if(remote_turn_active && (fault || fabsf(remote_turn_yaw)>=REMOTE_TURN_DEGREES)) {
            Remote_TurnEnd(fault?5:1);N20_Test_Stop();
            if(fault)++remote_control.errors;
        }else if(remote_turn_active&&remote_control.manual_pwm){
            float power=fminf(fminf(duty,REMOTE_DIRECT_MAX_DUTY_PERCENT),
                fabsf(remote_control.left_pwm_percent)+WHEEL_PID_RISE_PERCENT_PER_S*(dt/1000.0f));
            float left=cmd=='L'?-power:power,right=-left;
            N20_SetDriveFine((int16_t)lroundf(left*AVOID_LEFT_POLARITY*10),
                            (int16_t)lroundf(right*AVOID_RIGHT_POLARITY*10));
            remote_control.left_pwm_percent=left;remote_control.right_pwm_percent=right;
            remote_control.left_pwm10=(int16_t)lroundf(left*10);remote_control.right_pwm10=(int16_t)lroundf(right*10);
            remote_control.left_pwm=(int8_t)lroundf(left);remote_control.right_pwm=(int8_t)lroundf(right);
        }
        __set_PRIMASK(irq);
        /* PID turns use the same per-wheel gains as straight driving. */
        if(remote_turn_active&&!remote_control.manual_pwm&&now-remote_straight_tick>=20U){
            float step_dt=(now-remote_straight_tick)/1000.0f;
            uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
            int left_direction=cmd=='L'?-1:1;
            float dl=left_direction*Remote_TurnDelta(left,remote_turn_left_previous)*ROBOT_LEFT_ENCODER_SIGN*
                ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
            float dr=-left_direction*Remote_TurnDelta(right,remote_turn_right_previous)*ROBOT_RIGHT_ENCODER_SIGN*
                ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
            remote_turn_left_previous=left;remote_turn_right_previous=right;remote_straight_tick=now;
            remote_control.left_mm_s+=.35f*(dl/step_dt-remote_control.left_mm_s);
            remote_control.right_mm_s+=.35f*(dr/step_dt-remote_control.right_mm_s);
            float remaining=fmaxf(0,REMOTE_TURN_DEGREES-fmaxf(fabsf(remote_turn_yaw),fabsf(remote_control.encoder_turn_deg)));
            float wheel_mm=remaining*ROBOT_PI/180*ROBOT_TRACK_WIDTH_MM*.5f;
            float desired=fminf(remote_control.target_mm_s,fmaxf(10,sqrtf(120*wheel_mm)));
            remote_turn_speed_target=fminf(desired,remote_turn_speed_target+60*step_dt);
            float l=left_direction*WheelPID_Step(&remote_wheel_pid[0],remote_turn_speed_target,remote_control.left_mm_s,step_dt,
                remote_control.pid_gains[0]/(float)REMOTE_GAIN_SCALE,remote_control.pid_gains[1]/(float)REMOTE_GAIN_SCALE,
                remote_control.pid_gains[2]/(float)REMOTE_GAIN_SCALE,REMOTE_MAX_DUTY_PERCENT);
            float r=-left_direction*WheelPID_Step(&remote_wheel_pid[1],remote_turn_speed_target,remote_control.right_mm_s,step_dt,
                remote_control.pid_gains[3]/(float)REMOTE_GAIN_SCALE,remote_control.pid_gains[4]/(float)REMOTE_GAIN_SCALE,
                remote_control.pid_gains[5]/(float)REMOTE_GAIN_SCALE,REMOTE_MAX_DUTY_PERCENT);
            irq=__get_PRIMASK();__disable_irq();
            if(remote_turn_active&&remote_control.command==cmd&&HAL_GetTick()-remote_last_motion<REMOTE_TIMEOUT_MS){
                if(!isfinite(dl)||!isfinite(dr)||fabsf(dl)>20||fabsf(dr)>20||dl< -3||dr< -3){
                    Remote_TurnEnd(5);remote_control.pid_fault=2;N20_Test_Stop();++remote_control.errors;
                }else{
                    N20_SetDriveClosedLoopHold(l*AVOID_LEFT_POLARITY,r*AVOID_RIGHT_POLARITY);
                    remote_control.turn_target_mm_s=remote_turn_speed_target;
                    remote_control.left_pwm_percent=l;remote_control.right_pwm_percent=r;
                    remote_control.left_pwm10=(int16_t)lroundf(l*10);remote_control.right_pwm10=(int16_t)lroundf(r*10);
                    remote_control.left_pwm=(int8_t)lroundf(l);remote_control.right_pwm=(int8_t)lroundf(r);
                }
            }
            __set_PRIMASK(irq);
        }
        cmd=remote_control.command;
    }
    /* A power selector change during one turn must not reset its angle origin. */
    if(remote_turn_active&&cmd==remote_applied)remote_applied_duty=duty;
    if (!Remote_Motion(cmd)) {
        remote_control.pid_active=0;
        remote_control.left_mm_s=remote_control.right_mm_s=0;
        if (remote_applied!='S') { N20_Test_Stop(); remote_neutral_since=HAL_GetTick(); }
        remote_applied='S'; remote_waiting_neutral=0;
    } else if (cmd!=remote_applied || duty!=remote_applied_duty) {
        if (remote_applied!='S' && cmd!=remote_applied) {
            N20_Test_Stop(); remote_applied='S'; remote_waiting_neutral=1; remote_neutral_since=HAL_GetTick();
        }
        if (cmd!=remote_applied && HAL_GetTick()-remote_neutral_since<100U) remote_waiting_neutral=1;
        if (!remote_waiting_neutral || HAL_GetTick()-remote_neutral_since>=100U) {
            if(cmd=='L'||cmd=='R') {
                /* Wheels have been stopped for >=100 ms. */
                if(MPU_Test_ReadNow(5U)!=HAL_OK || !mpu_test.valid ||
                   !isfinite(mpu_test.gz_dps) || fabsf(mpu_test.gz_dps)>5.0f) {
                    remote_control.turn_command=cmd;remote_control.turn_result=5;
                    N20_Test_Stop(); remote_control.command='S'; ++remote_control.errors; return;
                }
                remote_turn_bias=mpu_test.gz_dps; remote_turn_yaw=remote_turn_previous_rate=0;
            }
            int l=0,r=0;
            if(cmd=='F') l=r=duty;
            if(cmd=='B') l=r=-(int)duty;
            if(cmd=='L') {l=-(int)duty;r=duty;}
            if(cmd=='R') {l=duty;r=-(int)duty;}
            uint32_t primask=__get_PRIMASK();
            __disable_irq();
            if (!remote_auto_requested && cmd==remote_control.command && HAL_GetTick()-remote_last_motion<REMOTE_TIMEOUT_MS) {
                if(cmd=='L'||cmd=='R') {
                    if(!ROBOT_ENCODERS_CALIBRATED) {
                        remote_control.command='S'; __set_PRIMASK(primask); return;
                    }
                    remote_turn_left_start=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
                    remote_turn_right_start=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
                    remote_turn_started=HAL_GetTick(); remote_turn_active=1;
                    remote_turn_imu_tick=remote_turn_started;
                    remote_control.turn_deg=0;
                    remote_control.encoder_turn_deg=0;
                    remote_control.turn_command=cmd;remote_control.turn_result=0;remote_control.turn_target_mm_s=0;
                    remote_turn_left_previous=remote_turn_left_start;remote_turn_right_previous=remote_turn_right_start;
                    remote_turn_speed_target=0;remote_straight_tick=remote_turn_started;
                    remote_control.left_mm_s=remote_control.right_mm_s=0;
                    remote_wheel_pid[0]=(WheelPID){0};remote_wheel_pid[1]=(WheelPID){0};
                    remote_control.pid_active=!remote_control.manual_pwm;
                    l=r=0; /* Both control modes ramp from rest. */
                }
                if(cmd=='F'||cmd=='B') {
                    remote_control.turn_command=0;
                    remote_straight_left_previous=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
                    remote_straight_right_previous=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
                    remote_straight_left_mm=remote_straight_right_mm=0;
                    remote_control.straight_skew_mm=0; remote_straight_tick=HAL_GetTick();
                    remote_left_progress_tick=remote_right_progress_tick=remote_straight_tick;
                    remote_left_progress=remote_right_progress=remote_speed_target=0;
                    remote_wheel_pid[0]=(WheelPID){0};remote_wheel_pid[1]=(WheelPID){0};
                    remote_speed_guard=(SpeedGuard){0};remote_guard_trace_valid=remote_guard_trace_pending=0;
                    remote_control.speed_guard_action=0;remote_control.speed_cuts=0;
                    remote_control.left_mm_s=remote_control.right_mm_s=0;
                    remote_control.pid_active=1;
                    remote_run_counts[0]=remote_run_counts[1]=0;
                    remote_run_started=remote_straight_tick;remote_run_stop_reason=0;remote_run_command=cmd;
                    remote_run_trial_target=remote_control.trial_state==1?remote_control.trial_target_mm:0;
                    if(!remote_run_trial_target&&(remote_manual_distance.state!=1||remote_manual_distance.command!=cmd))Remote_ManualDistanceBegin(cmd);
                    /* Preserve an unsent capture; never block driving to upload it. */
                    if(!remote_speed_trace_pending&&(remote_run_trial_target||remote_speed_trace_requested))
                        Remote_SpeedTraceBegin(remote_run_trial_target==200?'T':remote_run_trial_target==300?'U':remote_run_trial_target==500?'V':cmd,remote_run_trial_target,remote_straight_tick,remote_run_trial_target?200:remote_speed_trace_requested_limit);
                    remote_trial_left_previous=remote_straight_left_previous;
                    remote_trial_right_previous=remote_straight_right_previous;
                    remote_trial_left_counts=remote_trial_right_counts=0;
                    remote_trial_velocity=remote_trial_speed_position=0;remote_trial_speed_tick=remote_straight_tick;
                    remote_trial_full_brake=0;
                    remote_control.brake_at_mm=remote_control.brake_speed_mm_s=remote_control.brake_coast_mm=0;
                    remote_control.brake_model_ms=remote_trial_brake_model.seconds*1000;
                    remote_trial_odometry_active=remote_control.trial_state==1;
                    remote_run_peak_left=remote_run_peak_right=0;remote_run_pwm_left=remote_run_pwm_right=0;
                    /* Motor stays off until the first feedback update. */
                    l=r=0;
                }
                N20_SetDrive((int8_t)(l*AVOID_LEFT_POLARITY),(int8_t)(r*AVOID_RIGHT_POLARITY));
                remote_control.left_pwm=l; remote_control.right_pwm=r;
                remote_control.left_pwm10=l*10; remote_control.right_pwm10=r*10;
                remote_control.left_pwm_percent=(float)l;remote_control.right_pwm_percent=(float)r;
                remote_applied=cmd; remote_applied_duty=duty; remote_waiting_neutral=0;
            }
            __set_PRIMASK(primask);
        }
    }
#include "remote_straight.inc"
    if(remote_applied=='S') {
        remote_control.left_pwm=remote_control.right_pwm=0;
        remote_control.left_pwm10=remote_control.right_pwm10=0;
        remote_control.left_pwm_percent=remote_control.right_pwm_percent=0;
    }
    IR_Test_Task();
    uint8_t idle_scan=RemoteControl_IdleRangeScan();
    if(idle_scan && Telemetry_SendSurvey())return; /* it owns the link until sent */
    if(pwm_scan || (idle_scan && HAL_GetTick()-remote_last_report<3000U))Telemetry_SendPwmRanges();
    if(HAL_GetTick()-remote_last_pid_report>=250U && HAL_GetTick()-remote_last_report<3000U) {
        remote_last_pid_report=HAL_GetTick();Telemetry_SendPidFrame();
    }
    if (HAL_GetTick()-remote_last_report>=3000U) {
        remote_last_report=HAL_GetTick();
        if(pwm_scan)return; /* Timed PWM ranges already scheduled above. */
        if(remote_applied=='S' && !Remote_Motion(remote_control.command)) {
            if(!idle_scan)for(uint8_t i=0;i<VL53_TEST_COUNT;++i)VL53_Test_ReadOne(i);
            MPU_Test_Task();
        } else {
            /* Do not block on I2C while driving, or display old samples as live. */
            for(uint8_t i=0;i<VL53_TEST_COUNT;++i)vl53_test[i].valid=0;
            mpu_test.valid=0;
        }
        Telemetry_SendFrame();
    }
}
