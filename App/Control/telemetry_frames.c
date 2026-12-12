#include "telemetry_test.h"
#include "vl53_test.h"
#include "mpu_test.h"
#include "ir_test.h"
#include <stdio.h>
#include <math.h>
#include "remote_control.h"
#include "nav_run.h"
#include "motion_check.h"
#include "imu_check.h"
#include "hardware_test.h"
#include "avoid_test.h"
#include "motor_ident.h"
#include "robot_geometry.h"
#include "n20_test.h"
#include "nav_trace.h"

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
#include "telemetry_private.h"
#include "nav_live.h"
static char pid_line[1280]; /* shared, protected by huart1.gState */
static uint32_t nav_config_seq,nav_live_tick,nav_route_epoch;
static uint32_t nav_live_obstacle_ms;
static uint16_t nav_route_cursor;
static uint8_t nav_have_config,nav_fault_sent;
static uint8_t nav_live_since_route;
static volatile uint8_t nav_route_requested;
static volatile uint8_t survey_requested;
static uint8_t survey_offset;

void Telemetry_SendPwmRanges(void)
{
    static uint32_t last;
    uint32_t now=HAL_GetTick();
    if(now-last<500U || huart1.gState!=HAL_UART_STATE_READY)return;
    int n=snprintf(pid_line,sizeof(pid_line),"{\"v\":1,\"ms\":%lu,\"pwm_tof\":1,\"vl_live\":[",(unsigned long)now);
    for(unsigned i=0;i<VL53_TEST_COUNT;++i){
        const volatile VL53_TestState *s=&vl53_test[i];
        uint32_t age=now-s->last_sample_ms;
        if(!s->samples || age>65535U)age=65535U;
        if(n<=0 || (size_t)n>=sizeof(pid_line))return;
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s[%u,%u,%u,%u,%lu,%lu]",
            i?",":"",s->ready,s->valid,s->filtered_mm,s->range_status,(unsigned long)age,(unsigned long)s->samples);
    }
    if(n<=0 || (size_t)n>=sizeof(pid_line)-5)return;
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"]}\r\n");
    if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)n)==HAL_OK)last=now;
}

void Telemetry_SendIdentFrame(void)
{
    if(huart1.gState!=HAL_UART_STATE_READY||motor_ident.state!=2)return;
    static char line[768];
    unsigned offset=motor_ident.tx_index,total=motor_ident.count;
    unsigned end=offset+4U;if(end>total)end=total;
    int n=snprintf(line,sizeof(line),"{\"v\":1,\"ms\":%lu,\"sysid\":{\"id\":%lu,\"state\":%u,\"reason\":%u,\"total\":%u,\"offset\":%u,\"pwm_scale\":1000000,\"pwm_mode\":\"fractional_average\",\"pwm_period\":%lu,\"geom\":[%ld,%ld,%ld,%d,%d],\"rows\":[",
        (unsigned long)HAL_GetTick(),(unsigned long)motor_ident.id,end>=total?3U:2U,
        (unsigned)motor_ident.reason,total,offset,(unsigned long)(__HAL_TIM_GET_AUTORELOAD(&htim1)+1U),(long)(ROBOT_WHEEL_DIAMETER_MM*1000),
        (long)(ROBOT_LEFT_COUNTS_PER_WHEEL_REV*1000),(long)(ROBOT_RIGHT_COUNTS_PER_WHEEL_REV*1000),
        ROBOT_LEFT_ENCODER_SIGN,ROBOT_RIGHT_ENCODER_SIGN);
    for(unsigned i=offset;i<end&&n>0&&(unsigned)n<sizeof(line);++i){
        const MotorIdentSample *s=&motor_ident_samples[i];
        int32_t average=(s->pwm_u6+s->right_pwm_u6)/2;
        if(motor_ident.speed_test)
            n+=snprintf(line+n,sizeof(line)-(unsigned)n,"%s[%u,%ld,%d,%d,%ld,%ld]",i==offset?"":",",s->dt_ms,(long)average,s->left_delta,s->right_delta,(long)s->pwm_u6,(long)s->right_pwm_u6);
        else
            n+=snprintf(line+n,sizeof(line)-(unsigned)n,"%s[%u,%ld,%d,%d]",i==offset?"":",",s->dt_ms,(long)average,s->left_delta,s->right_delta);
    }
    if(n<=0||(unsigned)n>=sizeof(line)-5U){++telemetry_tx_errors;return;}
    n+=snprintf(line+n,sizeof(line)-(unsigned)n,"],\"speed_test\":%u,\"speed_warnings\":%u,\"pwm_diag\":[",(unsigned)motor_ident.speed_test,(unsigned)motor_ident.speed_warnings);
    for(unsigned i=0;i<15&&n>0&&(unsigned)n<sizeof(line);++i)
        n+=snprintf(line+n,sizeof(line)-(unsigned)n,"%s%ld",i?",":"",(long)motor_ident_diag[i]);
    if(n<=0||(unsigned)n>=sizeof(line)-6U){++telemetry_tx_errors;return;}
    n+=snprintf(line+n,sizeof(line)-(unsigned)n,"]}}\r\n");
    if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)line,(uint16_t)n)!=HAL_OK){++telemetry_tx_errors;return;}
    motor_ident.tx_index=(uint16_t)end;
    if(end>=total)motor_ident.state=3;
}

void Telemetry_SendPidFrame(void)
{
    if(huart1.gState!=HAL_UART_STATE_READY)return;
    const NavTraceInfo *nt=NavTrace_Info();
    if(nt->state==2&&TraceAtRest()){
        uint16_t rows;int size=NavTrace_Format(pid_line,sizeof(pid_line),HAL_GetTick(),&rows);
        if(size>0){
            --size;int add=snprintf(pid_line+size,sizeof(pid_line)-(size_t)size,
                ",\"ctrl\":[%u,%lu,%u],\"nav\":[%u,%u,%ld,%ld,%ld,%u,%u,%lu]}\r\n",
                (unsigned)remote_control.mode,(unsigned long)remote_control.received,(unsigned)(remote_control.mode==2?nav_run.error:0),
                (unsigned)nav_run.phase,(unsigned)nav_run.error,(long)nav_run.pose.x_mm,(long)nav_run.pose.y_mm,
                (long)(nav_run.pose.yaw_rad*572.957795f),(unsigned)nav_run.waypoint,(unsigned)nav_run.length,(unsigned long)nav_run.travel_mm);
            if(add>0&&(size_t)add<sizeof(pid_line)-(size_t)size){
                if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)(size+add))==HAL_OK)NavTrace_Sent(rows);
                else ++telemetry_tx_errors;
            }else ++telemetry_tx_errors;
        }
        return;
    }
    int32_t run[13]={0};RemoteControl_RunRecord(run);
    N20PWMReport pwm=(motor_ident.state==1||remote_control.pid_active)?N20_PWMReportPeek():N20_PWMReport();
    int n=snprintf(pid_line,sizeof(pid_line),
        "{\"v\":1,\"ms\":%lu,\"pid\":[%lu,%u,%u,%u,%u,%u,%u,%u,%ld,%ld,%d,%d,%ld,%u,%u],\"pwm10\":[%d,%d],\"run\":[%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld],\"trial\":[%u,%ld,%ld,%lu,%u],\"ident\":[%lu,%u,%u,%u],\"gain_scale\":%lu,\"pwm_u6\":[%ld,%ld],\"pwm_hw\":[%lu,%lu,%lu,%lu,%lu,%u]}\r\n",
        (unsigned long)HAL_GetTick(),(unsigned long)remote_control.pid_seq,
        (unsigned)remote_control.pid_gains[0],(unsigned)remote_control.pid_gains[1],
        (unsigned)remote_control.pid_gains[2],(unsigned)remote_control.pid_gains[3],
        (unsigned)remote_control.pid_gains[4],(unsigned)remote_control.pid_gains[5],
        (unsigned)remote_control.target_mm_s,(long)(remote_control.left_mm_s*10),
        (long)(remote_control.right_mm_s*10),(int)remote_control.left_pwm,(int)remote_control.right_pwm,
        (long)(remote_control.straight_skew_mm*10),(unsigned)remote_control.pid_fault,
        (unsigned)remote_control.pid_active,
        (int)remote_control.left_pwm10,(int)remote_control.right_pwm10,
        (long)run[0],(long)run[1],(long)run[2],(long)run[3],(long)run[4],
        (long)run[5],(long)run[6],(long)run[7],(long)run[8],(long)run[9],(long)run[10],
        (long)run[11],(long)run[12],(unsigned)remote_control.trial_state,
        (long)(remote_control.trial_left_mm*10),(long)(remote_control.trial_right_mm*10),
        (unsigned long)remote_control.trial_elapsed_ms,(unsigned)remote_control.trial_reason,
        (unsigned long)motor_ident.id,(unsigned)motor_ident.state,(unsigned)motor_ident.count,(unsigned)motor_ident.reason,(unsigned long)REMOTE_GAIN_SCALE,
        (long)(remote_control.left_pwm_percent*1000000),(long)(remote_control.right_pwm_percent*1000000),
        (unsigned long)pwm.period,(unsigned long)pwm.compare_left,(unsigned long)pwm.compare_right,
        (unsigned long)pwm.average_left_u6,(unsigned long)pwm.average_right_u6,(unsigned)pwm.fractional);
    if(n<=0||(size_t)n>=sizeof(pid_line)) {++telemetry_tx_errors;return;}
    n-=3; /* Replace the closing brace/CRLF with diagnostic fields. */
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"enc\":[%u,%u],\"motion_rev\":%u,\"manual_pwm\":%u,\"trial_target_mm\":%u,\"guard\":[%u,%lu],\"brake\":[%ld,%ld,%ld,%ld,%u]",
        (unsigned)(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),(unsigned)(uint16_t)__HAL_TIM_GET_COUNTER(&htim4),(unsigned)MOTION_REV,
        (unsigned)remote_control.manual_pwm,(unsigned)remote_control.trial_target_mm,(unsigned)remote_control.speed_guard_action,(unsigned long)remote_control.speed_cuts,
        (long)(remote_control.brake_at_mm*10),(long)(remote_control.brake_speed_mm_s*10),
        (long)(remote_control.brake_coast_mm*10),(long)(remote_control.brake_model_ms*10),
        (unsigned)remote_control.brake_active);
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"pwm_timing\":[%lu,%lu,%lu,%lu]",
        (unsigned long)pwm.clock_hz,(unsigned long)pwm.ccer,(unsigned long)pwm.cr1,(unsigned long)pwm.bdtr);
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"pwm_right\":[%lu,%lu,%lu,%lu,%lu]",
        (unsigned long)pwm.right_clock_hz,(unsigned long)pwm.right_period,
        (unsigned long)pwm.right_ccmr2,(unsigned long)pwm.right_ccer,(unsigned long)pwm.right_cr1);
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"ctrl_mode\":%u",(unsigned)remote_control.mode);
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_trace_status\":[%lu,%u,%u,%u,%u,%u,%u]",
            (unsigned long)nt->id,nt->state,nt->count,nt->interval_ms,nt->reason,nt->error,nt->changed);
    if(remote_control.mode==2){
        int32_t drive[14]={(int32_t)nav_run.phase,nav_run.target_mm_s,
            (int32_t)lroundf(nav_run.left_target*10),(int32_t)lroundf(nav_run.right_target*10),
            (int32_t)lroundf(nav_run.left_speed*10),(int32_t)lroundf(nav_run.right_speed*10),
            (int32_t)lroundf(nav_run.left_pwm_percent*1e6f),(int32_t)lroundf(nav_run.right_pwm_percent*1e6f)};
        for(unsigned i=0;i<6;++i)drive[8+i]=(int32_t)nav_run.pid_gains[i];
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_drive\":[");
        for(unsigned i=0;i<14&&n>0&&(size_t)n<sizeof(pid_line);++i)
            n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s%ld",i?",":"",(long)drive[i]);
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"]");
        /* PID packets can occupy the 9600-baud UART when a general frame is due. */
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,
            ",\"ctrl\":[2,%lu,%u],\"nav\":[%u,%u,%ld,%ld,%ld,%u,%u,%lu],\"nav_cal\":[%u,%u,%ld],\"nav_stalled\":%u",
            (unsigned long)remote_control.received,(unsigned)nav_run.error,
            (unsigned)nav_run.phase,(unsigned)nav_run.error,
            (long)nav_run.pose.x_mm,(long)nav_run.pose.y_mm,(long)(nav_run.pose.yaw_rad*572.957795f),
            (unsigned)nav_run.waypoint,(unsigned)nav_run.length,(unsigned long)nav_run.travel_mm,
            (unsigned)nav_run.calibration_samples,(unsigned)nav_run.calibration_rejected,(long)(nav_run.gyro_noise_dps*1000),(unsigned)nav_run.stalled_warning);
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_track\":[%ld,%ld,%u]",
            (long)lroundf(nav_run.tracking_error_mm*1000),(long)lroundf(nav_run.heading_error_rad*1000),
            (unsigned)lroundf(nav_run.speed_scale*1000));
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_avoid\":[%u,%u,%u,%u]",
            (unsigned)nav_run.obstacle_mode,(unsigned)nav_run.scan_index,(unsigned)nav_run.scan_count,(unsigned)nav_run.replans);
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
        if(nav_run.phase==NAV_RUN_FAULT){
            n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_fault\":[");
            for(unsigned i=0;i<7&&n>0&&(size_t)n<sizeof(pid_line);++i)
                n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s%ld",i?",":"",(long)nav_run.stop_diagnostics[i]);
            if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
            n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"],\"nav_follow\":%u",(unsigned)nav_run.follow_reason);
        }
    }
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    if(remote_control.mode!=2){
    /* speed_range shares this bounded frame; never add both. */
    if(!motor_ident.speed_test)n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"nav_limits\":[%lu,%lu,%lu]",(unsigned long)remote_control.limit_seq,
        (unsigned long)remote_control.limit_curve,(unsigned long)remote_control.limit_accel);
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    if(remote_control.turn_command){
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"manual_turn\":[%u,%u,%ld,%ld,%ld,%u]",
            (unsigned)remote_control.turn_command,
            (unsigned)(remote_control.command==remote_control.turn_command),
            (long)lroundf(remote_control.turn_deg*10),(long)lroundf(remote_control.encoder_turn_deg*10),
            (long)lroundf(remote_control.turn_target_mm_s*10),(unsigned)remote_control.turn_result);
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    }
    int32_t manual[8];RemoteControl_ManualDistance(manual);
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"manual_distance\":[");
    for(unsigned i=0;i<8&&n>0&&(size_t)n<sizeof(pid_line);++i)
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s%ld",i?",":"",(long)manual[i]);
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"]");
    }
    if(motor_ident.speed_test&&remote_control.mode!=2){
        int32_t range[12];MotorIdent_SpeedReport(range);
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"speed_range\":[");
        for(unsigned i=0;i<12&&n>0&&(size_t)n<sizeof(pid_line);++i)
            n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s%ld",i?",":"",(long)range[i]);
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"]");
    }
    int32_t trace[19];uint8_t traced=remote_control.mode==2?0:RemoteControl_GuardTrace(trace);
    if(traced){
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"guard_trace\":[");
        for(unsigned i=0;i<19&&n>0&&(size_t)n<sizeof(pid_line);++i)
            n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s%ld",i?",":"",(long)trace[i]);
        if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"]");
    }
    if(n<=0||(size_t)n>=sizeof(pid_line)-64U){++telemetry_tx_errors;return;}
    int32_t speed[18];RemoteControl_SpeedTraceInfo(speed);
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"speed_trace_status\":[%ld,%ld,%ld,%ld],\"speed_capture_limit\":%u",
        (long)speed[0],(long)speed[3],(long)speed[1],(long)speed[2],(unsigned)RemoteControl_SpeedTraceLimit());
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    uint16_t trace_rows=0;uint8_t trace_chunk=0;
    if(speed[3]==2&&!remote_control.pid_active&&remote_control.command=='S'&&
       !remote_control.brake_active&&remote_control.mode==0&&motor_ident.state!=1&&sizeof(pid_line)-(size_t)n>420U){
        int before=n;
        uint32_t io[5];RemoteControl_SpeedTraceZeroIO(io);
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,",\"speed_trace\":{\"id\":%ld,\"total\":%ld,\"offset\":%ld,\"reason\":%ld,\"command\":%ld,\"dropped\":%ld,\"changed\":%ld,\"start_ms\":%ld,\"target_mm\":%ld,\"config\":[%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld],\"geom\":[%ld,%ld,%ld,%d,%d],\"io_zero\":[%lu,%lu,%lu,%lu,%lu],\"rows\":[",
            (long)speed[0],(long)speed[1],(long)speed[2],(long)speed[4],(long)speed[6],
            (long)speed[5],(long)speed[16],(long)speed[17],(long)speed[15],
            (long)speed[7],(long)speed[8],(long)speed[9],(long)speed[10],
            (long)speed[11],(long)speed[12],(long)speed[13],(long)speed[14],
            (long)(ROBOT_WHEEL_DIAMETER_MM*1000),(long)(ROBOT_LEFT_COUNTS_PER_WHEEL_REV*1000),
            (long)(ROBOT_RIGHT_COUNTS_PER_WHEEL_REV*1000),ROBOT_LEFT_ENCODER_SIGN,ROBOT_RIGHT_ENCODER_SIGN,
            (unsigned long)io[0],(unsigned long)io[1],(unsigned long)io[2],(unsigned long)io[3],(unsigned long)io[4]);
        if(n<=0||(size_t)n>=sizeof(pid_line)-24U){n=before;}
        else{
            for(unsigned i=0;i<4U;++i){
                int32_t row[11];if(!RemoteControl_SpeedTraceRow((uint16_t)(speed[2]+i),row))break;
                char encoded[160];int used=snprintf(encoded,sizeof(encoded),"%s[%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld]",i?",":"",
                    (long)row[0],(long)row[1],(long)row[2],(long)row[3],(long)row[4],(long)row[5],
                    (long)row[6],(long)row[7],(long)row[8],(long)row[9],(long)row[10]);
                if(used<=0||(size_t)used>=sizeof(encoded)||(size_t)n+(size_t)used+24U>=sizeof(pid_line))break;
                n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"%s",encoded);++trace_rows;
            }
            if(!trace_rows&&speed[1]>speed[2])n=before;
            else{
                n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"],\"state\":%u}",speed[2]+trace_rows>=speed[1]?3U:2U);
                trace_chunk=1;
            }
        }
    }
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    /* Once, at object level: inside an open array it makes invalid JSON. */
    if(nav_run.replan_result){
        n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,
            ",\"avoid_diag\":[%u,%u,%ld,%ld,%lu,%lu,%lu,%lu]",
            (unsigned)nav_run.replan_result,(unsigned)nav_run.obstacle_sensor,
            (long)nav_run.obstacle_x_mm,(long)nav_run.obstacle_y_mm,
            (unsigned long)nav_run.obstacle_ms,(unsigned long)nav_run.confirm_ms,
            (unsigned long)nav_run.grid_plan_ms,(unsigned long)nav_run.curve_plan_ms);
    }
    if(n<=0||(size_t)n>=sizeof(pid_line)-4U){++telemetry_tx_errors;return;}
    n+=snprintf(pid_line+n,sizeof(pid_line)-(size_t)n,"}\r\n");
    if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)n)!=HAL_OK)++telemetry_tx_errors;
    else{
        nav_have_config=1;nav_config_seq=remote_control.pid_seq;
        nav_fault_sent=(remote_control.mode==2&&nav_run.phase==NAV_RUN_FAULT);
        if(traced)RemoteControl_GuardTraceSent();
        if(trace_chunk)RemoteControl_SpeedTraceSent(trace_rows);
    }
}

void Telemetry_RequestNavigationRoute(void){nav_route_requested=1;}
void Telemetry_RequestSurvey(void){survey_requested=1;}
uint8_t Telemetry_SendSurvey(void){
 if(survey_requested){survey_requested=0;survey_offset=1;} /* 1 + next step */
 if(!survey_offset)return 0;
 if(huart1.gState!=HAL_UART_STATE_READY)return 1;
 unsigned next=0;
 int n=NavRun_FormatSurvey(pid_line,sizeof(pid_line),HAL_GetTick(),survey_offset-1U,&next);
 if(n<=0){++telemetry_tx_errors;survey_offset=0;return 0;}
 if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)n)==HAL_OK)survey_offset=next?(uint8_t)(next+1U):0;
 return 1;
}
uint8_t Telemetry_NavigationNeedsConfig(void){
 if(nav_run.phase!=NAV_RUN_FAULT)nav_fault_sent=0;
 return !nav_have_config||nav_config_seq!=remote_control.pid_seq||
  (nav_run.phase==NAV_RUN_FAULT&&!nav_fault_sent)||
  (NavTrace_Info()->state==2&&TraceAtRest());
}
void Telemetry_SendNavigationFrame(void){
 if(huart1.gState!=HAL_UART_STATE_READY||remote_control.mode!=2)return;
 uint32_t now=HAL_GetTick(),epoch=Nav_RouteEpoch();
 if(nav_route_epoch!=epoch||nav_route_requested){nav_route_epoch=epoch;nav_route_cursor=0;nav_route_requested=0;}
 int n;uint16_t sent=0;
 /* A new obstacle goes out in a status frame first. */
 uint32_t obstacle_ms=nav_run.obstacle_ms;
 uint8_t new_obstacle=obstacle_ms!=0&&obstacle_ms!=nav_live_obstacle_ms;
 uint8_t live_due=new_obstacle||now-nav_live_tick>=400U;
 if(!new_obstacle&&nav_route_cursor<NavLive_Total()&&(!nav_route_cursor||!live_due||nav_live_since_route)){
  n=NavLive_FormatRoute(pid_line,sizeof(pid_line),now,nav_route_cursor,&sent);
  if(n>0&&HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)n)==HAL_OK){
   nav_route_cursor+=sent;nav_live_since_route=0;
  }
  else if(n>0)++telemetry_tx_errors;
 }else if(live_due){
  n=NavLive_Format(pid_line,sizeof(pid_line),now,remote_control.received);
  if(n>0&&HAL_UART_Transmit_IT(&huart1,(uint8_t*)pid_line,(uint16_t)n)==HAL_OK){
   nav_live_tick=now;nav_live_since_route=1;nav_live_obstacle_ms=obstacle_ms;
  }
  else if(n>0)++telemetry_tx_errors;
 }
}
