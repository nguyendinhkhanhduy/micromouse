#include "n20_test.h"
#include "n20_duty.h"

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
#include "n20_private.h"
volatile N20_PWMProbeState n20_pwm_probe;
static uint16_t probe_applied_left,probe_applied_right;
static uint32_t started;
static uint16_t previous_left, previous_right;
static int32_t EncoderDelta(uint16_t now, uint16_t previous)
{
    uint16_t delta = (uint16_t)(now - previous);
    return delta < 32768U ? (int32_t)delta : (int32_t)delta - 65536;
}

static void StartNext(void)
{
    N20_Test_Stop();
    n20_test.done = 0;
    n20_test.test_number = n20_test.test_number % 6U + 1U;
    n20_test.left_counts = n20_test.right_counts = 0;
    previous_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    previous_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    /* Standalone diagnostic: 50% duty, wheels lifted. */
    uint32_t duty = (__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U) / 2U;
    uint8_t test = n20_test.test_number;
    /* A: PA0/PA1 direction, PA8 PWMA. B: PA2/PA3 direction, PB10 PWMB. */
    if (test <= 2U || test >= 5U) {
        HAL_GPIO_WritePin(GPIOA, (test & 1U) ? GPIO_PIN_0 : GPIO_PIN_1, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
    }
    if (test >= 3U) {
        HAL_GPIO_WritePin(GPIOA, (test & 1U) ? GPIO_PIN_2 : GPIO_PIN_3, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,(__HAL_TIM_GET_AUTORELOAD(&htim2)+1U)/2U);
    }
    /* Latch all preloaded compare registers before enabling the driver. */
    htim1.Instance->EGR = TIM_EGR_UG;
    htim2.Instance->EGR = TIM_EGR_UG;
    started = HAL_GetTick();
    n20_test.running = 1;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
}

void N20_Test_Task(void)
{
    if (!n20_test.ready || n20_test.done) return;
    uint32_t now = HAL_GetTick();
    if (n20_test.running) {
        uint16_t left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
        uint16_t right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
        n20_test.left_counts += EncoderDelta(left, previous_left);
        n20_test.right_counts += EncoderDelta(right, previous_right);
        previous_left = left;
        previous_right = right;
        if (now - started >= 1000U) {
            N20_Test_Stop();
            ++n20_test.completed;
            if (n20_test.completed < 6U) {
                n20_test.done = 0;
                n20_wait_started = now;
                n20_wait_duration = 1500U;
            }
        }
    } else if (now - n20_wait_started >= n20_wait_duration) {
        StartNext();
    }
}

void N20_PWMProbe_Init(void)
{
    N20_Test_Init();
    N20_Test_Stop();
    n20_pwm_probe=(N20_PWMProbeState){.left_duty10=500,.right_duty10=500};
    probe_applied_left=probe_applied_right=UINT16_MAX;
    N20_PWMProbe_Task();
}

void N20_PWMProbe_Task(void)
{
    if(!n20_test.ready){n20_pwm_probe.ready=0;N20_Test_Stop();return;}
    uint16_t left=n20_pwm_probe.left_duty10,right=n20_pwm_probe.right_duty10;
    if(left>1000)left=1000;
    if(right>1000)right=1000;
    if(left==probe_applied_left&&right==probe_applied_right)return;
    /* No PID, fractional ISR, direction changes or bridge enable. */
    N20_Test_Stop();
    uint32_t lc=N20_DutyCompare(__HAL_TIM_GET_AUTORELOAD(&htim1)+1U,left);
    uint32_t rc=N20_DutyCompare(__HAL_TIM_GET_AUTORELOAD(&htim2)+1U,right);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,lc);
    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,rc);
    /* PWM channel preload is enabled by HAL_TIM_PWM_ConfigChannel. */
    n20_pwm_probe.left_high_ns=(uint32_t)((uint64_t)lc*1000000000ULL/n20_pwm_clock_hz);
    n20_pwm_probe.right_high_ns=(uint32_t)((uint64_t)rc*1000000000ULL/n20_pwm_right_clock_hz);
    probe_applied_left=left;probe_applied_right=right;n20_pwm_probe.ready=1;
}
