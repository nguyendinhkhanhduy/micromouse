#include "remote_private.h"

int32_t Remote_TurnDelta(uint16_t now, uint16_t before) {
    uint16_t d=(uint16_t)(now-before);
    return d<32768U?(int32_t)d:(int32_t)d-65536;
}
volatile ManualDistance remote_manual_distance;
void Remote_ManualDistanceBegin(uint8_t command){
    uint32_t id=remote_manual_distance.id+1,now=HAL_GetTick();
    remote_manual_distance=(ManualDistance){.id=id,.started=now,.last_move=now,
        .previous_left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),
        .previous_right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4),.state=1,.command=command};
}
void Remote_ManualDistanceTick(void){
    if(remote_manual_distance.state!=1&&remote_manual_distance.state!=2)return;
    uint32_t now=HAL_GetTick();
    if(remote_manual_distance.state==1&&(!remote_control.pid_active||
       remote_control.command!=remote_manual_distance.command||remote_control.mode)){
        remote_manual_distance.state=2;remote_manual_distance.stopped=now;
    }
    /* Do not include a subsequent turn, direction change or automatic test. */
    if(remote_auto_requested||motor_ident.requested||motor_ident.state==1||remote_control.trial_state==1||
       (remote_control.command!='S'&&remote_control.command!=remote_manual_distance.command)){
        remote_manual_distance.state=3;remote_manual_distance.finished=now;return;
    }
    uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    int32_t dl=Remote_TurnDelta(left,remote_manual_distance.previous_left),dr=Remote_TurnDelta(right,remote_manual_distance.previous_right);
    remote_manual_distance.previous_left=left;remote_manual_distance.previous_right=right;
    if(abs(dl)>200||abs(dr)>200){remote_manual_distance.state=4;remote_manual_distance.quality|=1;remote_manual_distance.finished=now;return;}
    remote_manual_distance.left+=dl;remote_manual_distance.right+=dr;
    if(dl||dr)remote_manual_distance.last_move=now;
    if(remote_manual_distance.state==2&&
       ((now-remote_manual_distance.stopped>=250U&&now-remote_manual_distance.last_move>=250U)||now-remote_manual_distance.stopped>=2000U)){
        if(now-remote_manual_distance.last_move<250U)remote_manual_distance.quality|=16;
        remote_manual_distance.state=3;remote_manual_distance.finished=now;
    }
}
void RemoteControl_ManualDistance(int32_t v[8]){
    uint32_t irq=__get_PRIMASK();__disable_irq();ManualDistance d=remote_manual_distance;__set_PRIMASK(irq);
    int direction=d.command=='B'?-1:1;
    float left=(float)d.left*direction*ROBOT_LEFT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
    float right=(float)d.right*direction*ROBOT_RIGHT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
    unsigned quality=d.quality;
    if(left< -3||right< -3)quality|=2;
    if(fabsf(left-right)>20)quality|=4;
    if((left>10&&right<1)||(right>10&&left<1))quality|=8;
    v[0]=(int32_t)d.id;v[1]=d.state;v[2]=d.command;
    v[3]=(int32_t)lroundf(left*10);v[4]=(int32_t)lroundf(right*10);v[5]=(int32_t)lroundf((left+right)*5);
    v[6]=d.id?(int32_t)(((d.state>=3)?d.finished:HAL_GetTick())-d.started):0;v[7]=(int32_t)quality;
}
volatile uint32_t remote_endpoint_brake_until;
volatile uint8_t remote_trial_odometry_active;
uint16_t remote_trial_left_previous;
uint16_t remote_trial_right_previous;
int32_t remote_trial_left_counts;
int32_t remote_trial_right_counts;
BrakeModel remote_trial_brake_model;
float remote_trial_velocity;
float remote_trial_speed_position;
uint32_t remote_trial_speed_tick;
uint8_t remote_trial_full_brake;
static int32_t guard_trace[19];
uint8_t remote_guard_trace_valid;
uint8_t remote_guard_trace_pending;
uint8_t RemoteControl_GuardTrace(int32_t values[19]) {
    if(!remote_guard_trace_pending)return 0;
    for(unsigned i=0;i<19;++i)values[i]=guard_trace[i];
    return 1;
}
void RemoteControl_GuardTraceSent(void){remote_guard_trace_pending=0;}
void Remote_GuardCapture(uint8_t action,uint32_t dt_ms,int32_t dl,int32_t dr){
    if(remote_guard_trace_valid)return;
    N20PWMReport p=N20_PWMReport();
    int32_t values[19]={action,(int32_t)HAL_GetTick(),(int32_t)dt_ms,dl,dr,
        (int32_t)(remote_control.left_pwm_percent*1000000),
        (int32_t)(remote_control.right_pwm_percent*1000000),
        (int32_t)p.period,(int32_t)p.compare_left,(int32_t)p.compare_right,
        (int32_t)p.average_left_u6,(int32_t)p.average_right_u6,(int32_t)p.samples,
        p.fractional,(int32_t)p.ccmr1,(int32_t)p.ccmr2,(int32_t)p.ccer,(int32_t)p.cr1,(int32_t)p.bdtr};
    for(unsigned i=0;i<19;++i)guard_trace[i]=values[i];
    remote_guard_trace_valid=remote_guard_trace_pending=1;
}
volatile uint8_t remote_trial_latched;
uint8_t remote_trial_command;
uint16_t remote_run_trial_target;
uint32_t remote_trial_timeout_ms;
uint32_t remote_trial_requested_at;
static int32_t run_records[8][13];
int32_t remote_run_counts[2];
uint32_t remote_run_id;
uint32_t remote_run_started;
uint8_t remote_run_slots;
uint8_t remote_run_write;
uint8_t remote_run_read;
volatile uint8_t remote_run_command;
volatile uint8_t remote_run_stop_reason;
static volatile uint32_t run_stopped;
float remote_run_peak_left;
float remote_run_peak_right;
int remote_run_pwm_left;
int remote_run_pwm_right;
static int32_t speed_trace_config[8];
volatile uint8_t remote_speed_trace_requested;
volatile uint16_t remote_speed_trace_requested_limit;
uint16_t remote_speed_trace_limit;
uint32_t remote_speed_trace_zero_io[5];
void RemoteControl_SpeedTraceZeroIO(uint32_t values[5]){for(unsigned i=0;i<5;++i)values[i]=remote_speed_trace_zero_io[i];}
uint32_t remote_speed_trace_id;
uint32_t remote_speed_trace_dropped;
static uint32_t speed_trace_started;
uint16_t remote_speed_trace_count;
uint16_t remote_speed_trace_sent;
static uint16_t speed_trace_distance;
uint8_t remote_speed_trace_active;
uint8_t remote_speed_trace_pending;
static uint8_t speed_trace_reason;
static uint8_t speed_trace_command;
uint8_t remote_speed_trace_changed;
void RemoteControl_SpeedTraceInfo(int32_t values[18]){
    if(drive_trace_owner!=TRACE_MANUAL){for(unsigned i=0;i<18;++i)values[i]=0;return;}
    values[0]=(int32_t)remote_speed_trace_id;values[1]=remote_speed_trace_count;values[2]=remote_speed_trace_sent;
    values[3]=remote_speed_trace_requested?4:remote_speed_trace_active?1:remote_speed_trace_pending?2:remote_speed_trace_id?3:0;
    values[4]=speed_trace_reason;values[5]=(int32_t)remote_speed_trace_dropped;values[6]=speed_trace_command;
    for(unsigned i=0;i<8;++i)values[7+i]=speed_trace_config[i];
    values[15]=speed_trace_distance;values[16]=remote_speed_trace_changed;values[17]=(int32_t)speed_trace_started;
}
uint8_t RemoteControl_SpeedTraceRow(uint16_t index,int32_t values[11]){
    if(drive_trace_owner!=TRACE_MANUAL||!remote_speed_trace_pending||index>=remote_speed_trace_count)return 0;
    for(unsigned i=0;i<11;++i)values[i]=speed_trace[index][i];
    return 1;
}
void RemoteControl_SpeedTraceSent(uint16_t rows){
    if(!remote_speed_trace_pending)return;
    if(rows>remote_speed_trace_count-remote_speed_trace_sent)return;
    remote_speed_trace_sent+=rows;
    if(remote_speed_trace_sent==remote_speed_trace_count)remote_speed_trace_pending=0;
}
uint16_t RemoteControl_SpeedTraceLimit(void){return remote_speed_trace_requested?remote_speed_trace_requested_limit:remote_speed_trace_limit;}
void Remote_SpeedTraceBegin(uint8_t command,uint16_t distance,uint32_t start,uint16_t limit){
    if(!NavTrace_UseManual()){remote_speed_trace_requested=0;return;}
    ++remote_speed_trace_id;remote_speed_trace_count=remote_speed_trace_sent=0;remote_speed_trace_dropped=0;
    remote_speed_trace_active=1;remote_speed_trace_requested=0;speed_trace_reason=remote_speed_trace_changed=0;
    speed_trace_distance=distance;speed_trace_started=start;speed_trace_command=command;
    speed_trace_config[0]=(int32_t)remote_control.pid_seq;
    for(unsigned i=0;i<6;++i)speed_trace_config[1+i]=(int32_t)remote_control.pid_gains[i];
    speed_trace_config[7]=remote_control.target_mm_s;
    for(unsigned i=0;i<5;++i)remote_speed_trace_zero_io[i]=0;
    remote_speed_trace_limit=limit;
}
void Remote_RunStop(uint8_t reason) {
    if(remote_control.trial_state==1) {
        remote_control.trial_reason=reason;
        remote_control.trial_state=reason==9?2:(reason==1||reason==2||reason==8)?3:4;
    }
    if(remote_run_command&&!remote_run_stop_reason){remote_run_stop_reason=reason;run_stopped=HAL_GetTick();}
}
void Remote_TrialBrake(float position,float velocity){
    remote_control.brake_at_mm=position;
    remote_control.brake_speed_mm_s=fmaxf(0,velocity);
    remote_control.brake_coast_mm=0;remote_trial_full_brake=0;
    remote_control.brake_active=1;
    Remote_RunStop(9);N20_Brake();remote_endpoint_brake_until=HAL_GetTick()+300U;
    remote_control.command='S';remote_control.pid_active=0;
    remote_control.left_pwm=remote_control.right_pwm=0;
    remote_control.left_pwm10=remote_control.right_pwm10=0;
    remote_control.left_pwm_percent=remote_control.right_pwm_percent=0;
}
void Remote_RunFinish(void) {
    if(!remote_run_command)return;
    /* The 20 cm row must include encoder travel during the brake hold, not just the counts at the instant the brake command was issued. */
    if(remote_run_stop_reason==9&&remote_endpoint_brake_until)return;
    if(remote_run_stop_reason==9&&remote_trial_full_brake&&!remote_control.pid_fault){
        float final=(remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f;
        remote_control.brake_coast_mm=fmaxf(0,final-remote_control.brake_at_mm);
        BrakeModel_Learn(&remote_trial_brake_model,remote_control.brake_speed_mm_s,remote_control.brake_coast_mm);
        remote_control.brake_model_ms=remote_trial_brake_model.seconds*1000;
        remote_trial_full_brake=0;
    }
    int32_t *r=run_records[remote_run_write];
    r[0]=(int32_t)++remote_run_id;r[1]=(int32_t)remote_run_started;
    r[2]=(int32_t)((remote_run_stop_reason&&remote_run_stop_reason!=9?run_stopped:HAL_GetTick())-remote_run_started);
    r[3]=remote_run_trial_target==200?'T':remote_run_trial_target==300?'U':remote_run_trial_target==500?'V':remote_run_command;
    r[4]=remote_run_stop_reason?remote_run_stop_reason:2;
    r[5]=remote_run_counts[0]+Remote_TurnDelta((uint16_t)__HAL_TIM_GET_COUNTER(&htim3),remote_straight_left_previous);
    r[6]=remote_run_counts[1]+Remote_TurnDelta((uint16_t)__HAL_TIM_GET_COUNTER(&htim4),remote_straight_right_previous);
    r[7]=(int32_t)(remote_run_peak_left*10);r[8]=(int32_t)(remote_run_peak_right*10);
    r[9]=(remote_run_pwm_left+9)/10;r[10]=(remote_run_pwm_right+9)/10;
    r[11]=remote_run_pwm_left;r[12]=remote_run_pwm_right;
    if(remote_speed_trace_active){remote_speed_trace_active=0;remote_speed_trace_pending=1;speed_trace_reason=(uint8_t)r[4];}
    remote_run_write=(remote_run_write+1)%8;if(remote_run_slots<8)++remote_run_slots;
    remote_run_command=0;
    if(!remote_endpoint_brake_until)N20_Test_Stop();
    remote_applied='S';remote_waiting_neutral=0;remote_neutral_since=HAL_GetTick();
    remote_control.left_pwm=remote_control.right_pwm=0;
    remote_control.left_pwm10=remote_control.right_pwm10=0;
    remote_control.left_pwm_percent=remote_control.right_pwm_percent=0;
}
uint8_t RemoteControl_RunRecord(int32_t values[13]) {
    if(!remote_run_slots)return 0;
    if(remote_run_read>=remote_run_slots)remote_run_read=0;
    for(unsigned i=0;i<13;++i)values[i]=run_records[remote_run_read][i];
    remote_run_read=(remote_run_read+1)%remote_run_slots;return 1;
}
