#include "remote_private.h"

volatile uint8_t remote_turn_active;
volatile uint8_t remote_turn_latched;
uint16_t remote_turn_left_start;
uint16_t remote_turn_right_start;
uint32_t remote_turn_started;
uint16_t remote_turn_left_previous;
uint16_t remote_turn_right_previous;
float remote_turn_speed_target;
uint32_t remote_turn_imu_tick;
float remote_turn_bias;
float remote_turn_yaw;
float remote_turn_previous_rate;
volatile uint8_t remote_watchdog_busy;

volatile uint8_t remote_auto_applied;
volatile uint8_t remote_auto_restart;
volatile uint8_t remote_local_route;
volatile uint8_t remote_button_stop; /* held until S/0/M */
static volatile uint16_t local_wait; /* 0=idle, UINT16_MAX=held, else ms left */
void Remote_CancelAuto(void) {
    remote_local_route=0;local_wait=0;
    if(remote_turn_active&&!remote_control.turn_result)remote_control.turn_result=6;
    remote_turn_active=0;
    remote_control.pid_active=0;
    remote_auto_requested=0; remote_auto_restart=1; Avoid_Test_Enable(0); NavRun_Enable(0); MotionCheck_Enable(0); remote_control.mode=0;
}

/* May run from SysTick: disable the bridge immediately; the main loop performs the full driver shutdown. */
void Remote_TurnEnd(uint8_t result){
    GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
    remote_turn_active=0;remote_control.pid_active=0;remote_control.command='S';
    remote_control.turn_result=result;remote_control.turn_target_mm_s=0;
}
uint8_t Remote_Motion(uint8_t c) { return c=='F'||c=='B'||c=='L'||c=='R'; }

/* Sample SW1 once per millisecond. */
#define LOCAL_START_DELAY_MS 1000U
static uint8_t AnythingActive(void)
{
    return remote_auto_requested || Remote_Motion(remote_control.command) || remote_control.pid_active ||
           remote_turn_active || remote_run_command || remote_control.trial_state==1 ||
           remote_endpoint_brake_until || motor_ident.requested || motor_ident.state==1;
}
/* Same driver actions as the S command, whoever started the motion. */
static void ButtonStop(void)
{
    GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
    remote_button_stop=1;
    remote_speed_trace_requested=0;
    MotorIdent_Stop(1);
    Remote_RunStop(1);
    Remote_CancelAuto();
    remote_control.command='S';
}
static uint8_t LocalStartAllowed(void)
{
    return remote_control.ready && n20_test.ready && !remote_auto_requested &&
           remote_control.command=='S' && remote_applied=='S' &&
           !remote_control.pid_active && !remote_control.pid_fault &&
           !remote_endpoint_brake_until && !motor_ident.requested && motor_ident.state!=1;
}
void RemoteControl_ButtonTick(uint8_t pressed)
{
    static uint8_t last, consecutive, released;
    static uint16_t held_ticks;
    enum { SURVEY_HOLD_MS = 1500 };
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(local_wait && !LocalStartAllowed())local_wait=0; /* anything else took over */
    if(local_wait==UINT16_MAX && pressed && held_ticks<SURVEY_HOLD_MS)++held_ticks;
    if(local_wait && local_wait!=UINT16_MAX){
        if(local_wait>1)--local_wait;
        else if(!pressed){
            local_wait=0;
            remote_local_route=1;
            remote_auto_restart=1;
            remote_auto_requested=held_ticks>=SURVEY_HOLD_MS ? 2 : 6;
            remote_control.timed_out=0;
        }
    }
    __set_PRIMASK(irq);
    if(pressed!=last){last=pressed;consecutive=0;}
    if(consecutive>=25)return;
    if(++consecutive!=25)return;
    irq=__get_PRIMASK();__disable_irq();
    if(!pressed){
        released=1;
        if(local_wait==UINT16_MAX)local_wait=LOCAL_START_DELAY_MS;
    }else if(released){
        released=0;
        if(AnythingActive())ButtonStop();
        else if(local_wait)local_wait=0; /* second press cancels the start */
        else if(LocalStartAllowed()){held_ticks=25;local_wait=UINT16_MAX;}
    }
    __set_PRIMASK(irq);
}

static void WatchdogUpdate(void)
{
    Remote_ManualDistanceTick();
    MotorIdent_WatchdogTick();
    /* Independent 1 ms endpoint monitor. */
    if(remote_trial_odometry_active){
        if(remote_control.trial_state==1||
           (remote_control.trial_state==2&&remote_endpoint_brake_until)){
            uint16_t left=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
            uint16_t right=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
            int32_t dl=Remote_TurnDelta(left,remote_trial_left_previous),dr=Remote_TurnDelta(right,remote_trial_right_previous);
            if(dl>200||dl< -200||dr>200||dr< -200){
                Remote_RunStop(5);GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
                remote_control.command='S';remote_control.pid_active=0;
                remote_control.pid_fault=2;remote_trial_odometry_active=0;return;
            }
            remote_trial_left_counts+=dl;remote_trial_right_counts+=dr;
            remote_trial_left_previous=left;remote_trial_right_previous=right;
            remote_control.trial_left_mm=remote_trial_left_counts*ROBOT_LEFT_ENCODER_SIGN*
                ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
            remote_control.trial_right_mm=remote_trial_right_counts*ROBOT_RIGHT_ENCODER_SIGN*
                ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
            remote_control.trial_elapsed_ms=HAL_GetTick()-remote_run_started;
            float position=(remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f;
            if(remote_control.trial_state==2)
                remote_control.brake_coast_mm=fmaxf(0,position-remote_control.brake_at_mm);
            uint32_t sample_ms=HAL_GetTick()-remote_trial_speed_tick;
            if(sample_ms>=10U){
                remote_trial_velocity=fmaxf(0,(position-remote_trial_speed_position)*1000/sample_ms);
                remote_trial_speed_position=position;remote_trial_speed_tick=HAL_GetTick();
            }
            if(remote_control.trial_state==1&&remote_control.pid_active&&
               remote_control.command=='F'&&
               position+BrakeModel_Lead(&remote_trial_brake_model,remote_trial_velocity)>=remote_control.trial_target_mm){
                Remote_TrialBrake(position,remote_trial_velocity);
            }
        }else remote_trial_odometry_active=0;
    }
    if(remote_control.trial_state==1&&HAL_GetTick()-remote_trial_requested_at>=remote_trial_timeout_ms) {
        Remote_RunStop(10);GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
        remote_control.command='S';remote_control.pid_active=0;
    }
    if(remote_control.pid_active&&HAL_GetTick()-remote_straight_tick>=100U) {
        Remote_RunStop(4);
        GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
        remote_control.command='S';remote_control.pid_active=0;remote_control.pid_fault=1;
        if(remote_turn_active)Remote_TurnEnd(4);
    }
    if(remote_turn_active) {
        float dl=Remote_TurnDelta((uint16_t)__HAL_TIM_GET_COUNTER(&htim3),remote_turn_left_start)*
            ROBOT_LEFT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
        float dr=Remote_TurnDelta((uint16_t)__HAL_TIM_GET_COUNTER(&htim4),remote_turn_right_start)*
            ROBOT_RIGHT_ENCODER_SIGN*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
        float angle=(dr-dl)/ROBOT_TRACK_WIDTH_MM*180.0f/ROBOT_PI;
        remote_control.encoder_turn_deg=angle;
        if(fabsf(angle)>=REMOTE_TURN_DEGREES)Remote_TurnEnd(2);
        else if(HAL_GetTick()-remote_turn_imu_tick>=60U)Remote_TurnEnd(4);
        else if(HAL_GetTick()-remote_turn_started>=(remote_control.manual_pwm?REMOTE_DIRECT_TURN_MAX_MS:REMOTE_PID_TURN_MAX_MS))Remote_TurnEnd(3);
    }
    if (remote_control.ready && (Remote_Motion(remote_control.command) || (remote_auto_requested && !remote_local_route) || motor_ident.state==1 || motor_ident.requested) &&
        HAL_GetTick()-remote_last_motion >= REMOTE_TIMEOUT_MS) {
        Remote_RunStop(3);
        /* Independent of blocking sensor reads/UART TX in the main loop. */
        GPIOB->BSRR = (uint32_t)GPIO_PIN_0 << 16U;
        remote_control.command = 'S';
        remote_control.timed_out = 1;
        MotorIdent_Stop(3);
        Remote_CancelAuto();
    }
}

void RemoteControl_WatchdogTick(void)
{
    /* Main-loop and SysTick calls share previous counters and count totals. */
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(remote_watchdog_busy){__set_PRIMASK(irq);return;}
    remote_watchdog_busy=1;__set_PRIMASK(irq);
    WatchdogUpdate();
    remote_watchdog_busy=0;
}

