/* Included inside RemoteControl_Task: use its cmd and duty snapshots. */
    /* 50 Hz wheel-speed PID plus a bounded travel-matching outer loop. */
    if((remote_applied=='F'||remote_applied=='B') && cmd==remote_applied && HAL_GetTick()-remote_straight_tick>=20U) {
        uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
        uint16_t right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
        int direction=remote_applied=='F'?1:-1;
        float dt=(HAL_GetTick()-remote_straight_tick)/1000.0f;
        N20PWMReport interval_pwm=N20_PWMReport();
        int32_t raw_dl=Remote_TurnDelta(left,remote_straight_left_previous);
        int32_t raw_dr=Remote_TurnDelta(right,remote_straight_right_previous);
        remote_run_counts[0]+=Remote_TurnDelta(left,remote_straight_left_previous);
        remote_run_counts[1]+=Remote_TurnDelta(right,remote_straight_right_previous);
        float dl=direction*Remote_TurnDelta(left,remote_straight_left_previous)*ROBOT_LEFT_ENCODER_SIGN*
            ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
        float dr=direction*Remote_TurnDelta(right,remote_straight_right_previous)*ROBOT_RIGHT_ENCODER_SIGN*
            ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
        remote_straight_left_mm+=dl;remote_straight_right_mm+=dr;
        uint8_t distance_done=0;
        if(remote_control.trial_state==1) {
            distance_done=(remote_control.trial_left_mm+remote_control.trial_right_mm)*0.5f>=remote_control.trial_target_mm;
        }
        remote_run_peak_left=fmaxf(remote_run_peak_left,fabsf(dl/dt));
        remote_run_peak_right=fmaxf(remote_run_peak_right,fabsf(dr/dt));
        remote_control.left_mm_s+=0.35f*(dl/dt-remote_control.left_mm_s);
        remote_control.right_mm_s+=0.35f*(dr/dt-remote_control.right_mm_s);
        remote_straight_left_previous=left; remote_straight_right_previous=right; remote_straight_tick=HAL_GetTick();
        float skew=remote_straight_left_mm-remote_straight_right_mm;
        remote_control.straight_skew_mm=skew;
        float desired=remote_control.target_mm_s;
        if(remote_control.trial_state==1) {
            float remaining=fmaxf(0,remote_control.trial_target_mm-(remote_straight_left_mm+remote_straight_right_mm)*0.5f);
            desired=fminf(desired,fmaxf(10,sqrtf(40*remaining)));
        }
        remote_speed_target=fminf(desired,remote_speed_target+60.0f*dt);
        float correction=WheelPID_Clamp(skew,-10,10);
        float tl=fmaxf(0,remote_speed_target-correction),tr=fmaxf(0,remote_speed_target+correction);
        if(remote_speed_trace_active){
            if(!remote_speed_trace_zero_io[0]&&remote_control.left_pwm_percent==0&&remote_control.right_pwm_percent==0&&
               (remote_control.left_mm_s>50||remote_control.right_mm_s>50)){
                remote_speed_trace_zero_io[0]=1;remote_speed_trace_zero_io[1]=interval_pwm.gpio_modes;
                remote_speed_trace_zero_io[2]=interval_pwm.gpio_alts;remote_speed_trace_zero_io[3]=interval_pwm.gpio_levels;
                remote_speed_trace_zero_io[4]=interval_pwm.dir_levels;
            }
            if(remote_speed_trace_count<remote_speed_trace_limit){
                int32_t row[11]={(int32_t)lroundf(dt*1000),raw_dl,raw_dr,
                    (int32_t)lroundf(tl*10),(int32_t)lroundf(tr*10),
                    (int32_t)lroundf(remote_control.left_mm_s*10),(int32_t)lroundf(remote_control.right_mm_s*10),
                    (int32_t)lroundf(remote_control.left_pwm_percent*1000000),
                    (int32_t)lroundf(remote_control.right_pwm_percent*1000000),
                    (int32_t)interval_pwm.average_left_u6,(int32_t)interval_pwm.average_right_u6};
                for(unsigned i=0;i<11;++i)speed_trace[remote_speed_trace_count][i]=row[i];
                ++remote_speed_trace_count;
                if(remote_speed_trace_count==remote_speed_trace_limit){remote_speed_trace_active=0;remote_speed_trace_pending=1;}
            }else ++remote_speed_trace_dropped;
        }
        uint8_t direct=remote_control.manual_pwm&&remote_control.trial_state!=1;
        float l=direction*WheelPID_Step(&remote_wheel_pid[0],tl,remote_control.left_mm_s,dt,
            remote_control.pid_gains[0]/(float)REMOTE_GAIN_SCALE,remote_control.pid_gains[1]/(float)REMOTE_GAIN_SCALE,
            remote_control.pid_gains[2]/(float)REMOTE_GAIN_SCALE,REMOTE_MAX_DUTY_PERCENT);
        float r=direction*WheelPID_Step(&remote_wheel_pid[1],tr,remote_control.right_mm_s,dt,
            remote_control.pid_gains[3]/(float)REMOTE_GAIN_SCALE,remote_control.pid_gains[4]/(float)REMOTE_GAIN_SCALE,
            remote_control.pid_gains[5]/(float)REMOTE_GAIN_SCALE,REMOTE_MAX_DUTY_PERCENT);
        if(remote_straight_left_mm-remote_left_progress>=1) {remote_left_progress=remote_straight_left_mm;remote_left_progress_tick=remote_straight_tick;}
        if(remote_straight_right_mm-remote_right_progress>=1) {remote_right_progress=remote_straight_right_mm;remote_right_progress_tick=remote_straight_tick;}
        uint8_t fault=(fabsf(dl)>20||fabsf(dr)>20||fabsf(skew)>20||
            remote_straight_left_mm< -3||remote_straight_right_mm< -3)?2:0;
        uint8_t guard=SpeedGuard_Step(&remote_speed_guard,dl/dt,dr/dt,
            remote_control.left_mm_s,remote_control.right_mm_s,
            remote_speed_target,(uint32_t)lroundf(dt*1000));
        if(!fault&&guard==2)fault=2;
        /* Allow a slow ramp to overcome static friction at startup. */
        uint32_t left_timeout=remote_left_progress<1?REMOTE_STARTUP_TIMEOUT_MS:REMOTE_PROGRESS_TIMEOUT_MS;
        uint32_t right_timeout=remote_right_progress<1?REMOTE_STARTUP_TIMEOUT_MS:REMOTE_PROGRESS_TIMEOUT_MS;
        if(!fault&&(remote_straight_tick-remote_left_progress_tick>=left_timeout||remote_straight_tick-remote_right_progress_tick>=right_timeout))fault=3;
        if(direct){
            /* Diagnostic manual power control: encoder is recorded, not used to set power. */
            float target=fminf(duty,REMOTE_DIRECT_MAX_DUTY_PERCENT);
            l=direction*fminf(target,fabsf(remote_control.left_pwm_percent)+WHEEL_PID_RISE_PERCENT_PER_S*dt);
            r=direction*fminf(target,fabsf(remote_control.right_pwm_percent)+WHEEL_PID_RISE_PERCENT_PER_S*dt);
            guard=0;
            fault=(!isfinite(dl)||!isfinite(dr)||fabsf(dl)>20||fabsf(dr)>20)?2:0;
        }
        uint32_t irq=__get_PRIMASK(); __disable_irq();
        if(!remote_auto_requested && remote_control.command==cmd && HAL_GetTick()-remote_last_motion<REMOTE_TIMEOUT_MS) {
            if(guard){
                Remote_GuardCapture(guard,(uint32_t)lroundf(dt*1000),raw_dl,raw_dr);
                if(!remote_control.speed_guard_action)++remote_control.speed_cuts;
            }
            /* Let the wheel PID regulate overspeed continuously, as in A*. */
            remote_control.speed_guard_action=guard;
            if(fault) {
                Remote_RunStop(fault==3?6:5);
                N20_Test_Stop(); remote_control.command='S'; ++remote_control.errors;
                remote_control.pid_active=0;remote_control.pid_fault=fault;
                remote_control.left_pwm=remote_control.right_pwm=0;
                remote_control.left_pwm10=remote_control.right_pwm10=0;
                remote_control.left_pwm_percent=remote_control.right_pwm_percent=0;
            } else if(distance_done) {
                Remote_TrialBrake((remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f,remote_trial_velocity);
                remote_control.left_pwm=remote_control.right_pwm=0;
                remote_control.left_pwm10=remote_control.right_pwm10=0;
                remote_control.left_pwm_percent=remote_control.right_pwm_percent=0;
            } else if(l!=remote_control.left_pwm_percent||r!=remote_control.right_pwm_percent) {
                if(direct)N20_SetDriveFine((int16_t)lroundf(l*AVOID_LEFT_POLARITY*10),(int16_t)lroundf(r*AVOID_RIGHT_POLARITY*10));
                else N20_SetDriveClosedLoopHold(l*AVOID_LEFT_POLARITY,r*AVOID_RIGHT_POLARITY);
                remote_control.left_pwm_percent=l;remote_control.right_pwm_percent=r;
                remote_control.left_pwm10=(int16_t)lroundf(l*10);remote_control.right_pwm10=(int16_t)lroundf(r*10);
                remote_control.left_pwm=(int8_t)lroundf(l);
                remote_control.right_pwm=(int8_t)lroundf(r);
                if(ceilf(fabsf(l)*10)>remote_run_pwm_left)remote_run_pwm_left=(int)ceilf(fabsf(l)*10);
                if(ceilf(fabsf(r)*10)>remote_run_pwm_right)remote_run_pwm_right=(int)ceilf(fabsf(r)*10);
            }
        }
        __set_PRIMASK(irq);
    }
