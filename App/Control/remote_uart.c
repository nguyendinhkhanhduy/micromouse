#include "remote_private.h"

volatile uint8_t remote_auto_requested;
uint8_t remote_rx_byte;
volatile uint32_t remote_last_motion;
volatile uint8_t remote_rx_fault;

/* Bounded integer-only UART parser: @ uses legacy gain x1000; ~ uses x1000000. */
uint8_t remote_tuning_active;
static uint8_t tuning_bad;
static uint8_t tuning_index;
static uint8_t tuning_digits;
static uint32_t tuning_value;
static uint32_t tuning_started;
static uint32_t tuning_values[8];
volatile uint32_t remote_tuning_pending[8];
static uint32_t tuning_scale;
volatile uint32_t remote_tuning_pending_scale;
volatile uint8_t remote_tuning_ready;
static uint8_t tuning_limits; /* ^id,curve,accel; packet, independent of PID */
static uint8_t TuningByte(uint8_t c) {
    if(c=='@'||c=='~'||c=='^') {
        tuning_limits=c=='^';
        tuning_scale=c=='~'?REMOTE_GAIN_SCALE:1000U;
        remote_tuning_active=1;tuning_bad=tuning_index=tuning_digits=0;
        tuning_value=0;tuning_started=HAL_GetTick();return 1;
    }
    if(!remote_tuning_active)return 0;
    /* S can interrupt an incomplete packet immediately. */
    if(c=='S'||c=='s'){remote_tuning_active=0;return 0;}
    if(HAL_GetTick()-tuning_started>200U)tuning_bad=1;
    if(c>='0'&&c<='9') {
        if(++tuning_digits>7)tuning_bad=1;
        if(!tuning_bad)tuning_value=tuning_value*10U+(c-'0');
    } else if(c==','||c==';') {
        if(!tuning_digits||tuning_index>=8)tuning_bad=1;
        if(!tuning_bad)tuning_values[tuning_index++]=tuning_value;
        tuning_value=0;tuning_digits=0;
        if(c==';') {
            if(tuning_limits) {
                if(!tuning_bad&&tuning_index==3&&tuning_values[0]>0&&tuning_values[0]<=999999U&&
                   (tuning_values[1]==PATH_CURVE_AUTO||
                    (tuning_values[1]>=PATH_LIMIT_CURVE_MIN&&tuning_values[1]<=PATH_LIMIT_CURVE_MAX))&&
                   tuning_values[2]>=PATH_LIMIT_ACCEL_MIN&&tuning_values[2]<=PATH_LIMIT_ACCEL_MAX) {
                    remote_control.limit_curve=tuning_values[1];remote_control.limit_accel=tuning_values[2];
                    remote_control.limit_seq=tuning_values[0];
                }
            } else if(!tuning_bad&&tuning_index==8&&tuning_values[0]>0&&tuning_values[0]<=999999U&&
               tuning_values[1]<=2U*tuning_scale&&tuning_values[2]<=5U*tuning_scale&&tuning_values[3]<=tuning_scale/10U&&
               tuning_values[4]<=2U*tuning_scale&&tuning_values[5]<=5U*tuning_scale&&tuning_values[6]<=tuning_scale/10U&&
               tuning_values[7]>=10&&tuning_values[7]<=65535U) {
                for(unsigned i=0;i<8;++i)remote_tuning_pending[i]=tuning_values[i];
                remote_tuning_pending_scale=tuning_scale;
                remote_tuning_ready=1;
            }
            remote_tuning_active=0;
        }
    } else tuning_bad=1;
    return 1;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1 || !remote_control.ready) return;
    uint8_t c = remote_rx_byte;
    if(TuningByte(c))goto rearm;
    if (c >= 'a' && c <= 'z') c = (uint8_t)(c - 'a' + 'A');
    if(c=='?'){Telemetry_RequestNavigationRoute();goto rearm;} /* display only */
    if(c=='!'){
        /* Saved survey, only with the car stopped; never renews a lease. */
        if(!remote_control.pid_active&&!Remote_Motion(remote_control.command)&&
           (!remote_auto_requested||((remote_auto_requested==2||remote_auto_requested==6)&&(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT))))Telemetry_RequestSurvey();
        goto rearm;
    }
    if(c=='H'){
        if(!remote_control.pid_active&&!Remote_Motion(remote_control.command)&&
           (!remote_auto_requested||((remote_auto_requested==2||remote_auto_requested==6)&&(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT))))NavTrace_RequestReplay();
        goto rearm;
    }
    if(remote_button_stop){
        if(c!='S' && c!='0' && c!='M')goto rearm;
        remote_button_stop=0;
    }
    if(remote_local_route && c!='S' && c!='0' && c!='M')goto rearm;
    if(c=='Q'||c=='G') {
        if(remote_auto_requested||remote_control.pid_active||remote_turn_active||remote_run_command||Remote_Motion(remote_control.command))goto rearm;
        if(motor_ident.state==1||motor_ident.requested||
           (c=='G'?MotorIdent_RequestSpeedTest():MotorIdent_Request()))remote_last_motion=HAL_GetTick();
        goto rearm;
    }
    if(c=='W'||c=='X'||c=='Y'||c=='Z'){
        /* Recording request is not motion and must not renew its lease. */
        if(n20_test.ready&&!remote_auto_requested&&!remote_turn_active&&motor_ident.state!=1&&!motor_ident.requested&&
           !remote_speed_trace_pending&&remote_control.trial_state!=1){
            remote_speed_trace_requested_limit=c=='W'?25:c=='X'?50:c=='Y'?100:200;
            remote_speed_trace_requested=1;
        }
        goto rearm;
    }
    if((motor_ident.state==1||motor_ident.requested)&&c!='S'&&c!='0'&&c!='M')goto rearm;
    if(c=='T'||c=='U'||c=='V') {
        if(remote_auto_requested||remote_control.pid_fault)goto rearm;
        if(remote_trial_latched) {
            if(remote_control.trial_state==1&&remote_control.command=='F'&&c==remote_trial_command)remote_last_motion=HAL_GetTick();
            goto rearm;
        }
        /* Only start from rest. Repeated T renews this one trial, never restarts it. */
        if(Remote_Motion(remote_control.command)||remote_control.pid_active||remote_run_command)goto rearm;
        remote_trial_latched=1;remote_trial_requested_at=remote_last_motion=HAL_GetTick();
        remote_control.manual_pwm=0; /* Distance trials always use feedback. */
        remote_trial_command=c;remote_control.trial_target_mm=c=='U'?300:c=='V'?500:200;
        remote_trial_timeout_ms=10000U+(uint32_t)remote_control.trial_target_mm*100U;
        remote_control.trial_state=1;remote_control.trial_reason=0;
        remote_control.trial_left_mm=remote_control.trial_right_mm=0;
        remote_control.trial_elapsed_ms=0;remote_control.timed_out=0;
        remote_control.command='F';++remote_control.received;goto rearm;
    }
    if(c=='N'||c=='P'||c=='O'||c=='I'||c=='J'||c=='K') {
        Remote_RunStop(8);
        remote_turn_active=0;
        remote_control.pid_active=0;
        uint8_t requested=c=='O'?6:c=='P'?2:c=='I'?3:c=='J'?4:c=='K'?5:1;
        if(remote_auto_requested && remote_auto_requested!=requested){Remote_CancelAuto();}
        if(!remote_auto_requested) {
            GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
            remote_control.command='S';
        }
        remote_auto_requested=requested; remote_last_motion=HAL_GetTick();
        remote_control.timed_out=0; ++remote_control.received;
    } else if(c=='M') {
        MotorIdent_Stop(1);MotorIdent_Rearm();
        remote_trial_latched=0;
        Remote_RunStop(8);
        remote_control.pid_fault=n20_test.ready?0:6;
        remote_turn_latched=0;
        Remote_CancelAuto(); remote_control.command='S';
        GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
        ++remote_control.received;
    } else if (Remote_Motion(c)||c=='E'||c=='D'||c=='A'||c=='C') {
        uint8_t direct=(c=='E'||c=='D'||c=='A'||c=='C');
        if(direct)c=c=='E'?'F':c=='D'?'B':c=='A'?'L':'R';
        if(remote_auto_requested) goto rearm; /* Select manual before manual motion. */
        if(remote_control.pid_fault)goto rearm;
        {
            /* Change control law only from rest; never convert a held run. */
            if(Remote_Motion(remote_control.command)&&direct!=remote_control.manual_pwm)goto rearm;
            remote_control.manual_pwm=direct;
        }
        if(remote_control.trial_state==1) {
            Remote_RunStop(2);remote_control.pid_active=0;
            GPIOB->BSRR=(uint32_t)GPIO_PIN_0<<16U;
        }
        if(c=='L'||c=='R') {
            /* Holding a button refreshes the lease, but never repeats a turn. */
            if(remote_turn_latched) {
                if(remote_control.command==c) remote_last_motion=HAL_GetTick();
                goto rearm;
            }
            remote_turn_latched=1;
        } else { remote_turn_latched=0; remote_turn_active=0; }
        if(c!=remote_control.command){Remote_RunStop(2);remote_control.pid_active=0;}
        remote_last_motion = HAL_GetTick();
        remote_control.command = c;
        remote_control.timed_out = 0;
        ++remote_control.received;
    } else if (c=='S'||c=='0') {
        if(remote_turn_active)remote_control.turn_result=6;
        remote_speed_trace_requested=0;
        MotorIdent_Stop(1);MotorIdent_Rearm();
        remote_trial_latched=0;
        Remote_RunStop(1);
        remote_control.pid_fault=n20_test.ready?0:6;
        remote_turn_latched=0;
        Remote_CancelAuto();
        remote_control.command = 'S';
        /* Web sends S to rearm after a successful trial. */
        if(!(remote_endpoint_brake_until&&remote_control.trial_state==2))
            GPIOB->BSRR = (uint32_t)GPIO_PIN_0 << 16U;
        ++remote_control.received;
    } else if (c>='1'&&c<='5') {
        uint8_t requested_duty=(uint8_t)((c-'0')*10U);
        remote_control.duty=requested_duty>REMOTE_DIRECT_MAX_DUTY_PERCENT?REMOTE_DIRECT_MAX_DUTY_PERCENT:requested_duty;
        ++remote_control.received;
    } /* CR/LF and unknown bytes do not refresh the dead-man timeout. */
rearm:
    if (HAL_UART_Receive_IT(&huart1, &remote_rx_byte, 1) != HAL_OK) remote_rx_fault = 1;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1 || !remote_control.ready) return;
    Remote_RunStop(7);
    MotorIdent_Stop(7);
    GPIOB->BSRR = (uint32_t)GPIO_PIN_0 << 16U;
    remote_control.command = 'S';
    Remote_CancelAuto(); remote_rx_fault = 1;
    ++remote_control.errors;
}

void RemoteControl_Init(void)
{
    Remote_CancelAuto(); remote_auto_applied=0; remote_rx_fault=0; remote_button_stop=0;
    remote_turn_latched=0;remote_turn_active=0;
    remote_trial_latched=0;
    remote_trial_command=0;remote_trial_timeout_ms=30000U;remote_run_trial_target=0;
    remote_speed_trace_id=remote_speed_trace_dropped=0;remote_speed_trace_count=remote_speed_trace_sent=0;
    remote_speed_trace_active=remote_speed_trace_pending=remote_speed_trace_changed=0;
    remote_speed_trace_requested=0;
    remote_speed_trace_limit=200;remote_speed_trace_requested_limit=25;
    remote_tuning_active=remote_tuning_ready=0;
    MotorIdent_Init();
    remote_run_slots=remote_run_write=remote_run_read=remote_run_command=remote_run_stop_reason=0;remote_run_id=0;
    remote_speed_guard=(SpeedGuard){0};remote_guard_trace_valid=remote_guard_trace_pending=0;
    remote_endpoint_brake_until=0;
    remote_trial_odometry_active=0;
    remote_manual_distance=(ManualDistance){0};
    remote_trial_brake_model=(BrakeModel){.seconds=.045f};remote_trial_full_brake=0;
    remote_control = (RemoteControlState){.command='S',.duty=REMOTE_MAX_DUTY_PERCENT,
        .pid_gains={80000,200000,0,80000,200000,0},.target_mm_s=30,.trial_target_mm=200,
        .limit_curve=PATH_LIMIT_CURVE_MAX,.limit_accel=PATH_LIMIT_ACCEL_MAX};
    N20_Test_Init();
    N20_Test_Stop();
    if (!n20_test.ready) { ++remote_control.errors;remote_control.pid_fault=6; }
    VL53_Test_InitSelected(0x0FU);
    MPU_Test_Init();
    IR_Test_Init();
    NavRun_BootPlan(); /* Motors off; do expensive map work before enabling UART RX. */
    remote_applied = 'S'; remote_applied_duty = 0; remote_waiting_neutral = 0;
    remote_neutral_since = remote_last_motion = remote_last_report = HAL_GetTick();
    remote_last_pid_report=HAL_GetTick();
    remote_control.ready = 1;
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    if (HAL_UART_Receive_IT(&huart1, &remote_rx_byte, 1) != HAL_OK) remote_rx_fault = 1;
}
