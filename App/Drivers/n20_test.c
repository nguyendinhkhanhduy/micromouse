#include "n20_test.h"
#include "n20_duty.h"

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
volatile N20_TestState n20_test;
#include "n20_private.h"
static int last_drive_a,last_drive_b;
static volatile uint8_t fractional_active;
static volatile uint32_t fractional_left,fractional_right;
static uint32_t phase_left,phase_right;
static uint32_t minimum_compare=1,minimum_compare_right=1;
uint32_t n20_pwm_clock_hz,n20_pwm_right_clock_hz;
uint32_t n20_wait_started,n20_wait_duration; /* Shared with n20_diagnostics.c. */
static volatile uint32_t sum_left,sum_right,sample_periods;

void N20_Test_Stop(void)
{
    __HAL_TIM_DISABLE_IT(&htim1,TIM_IT_UPDATE);
    fractional_active=0;fractional_left=fractional_right=0;
    phase_left=phase_right=0;sum_left=sum_right=sample_periods=0;
    last_drive_a=last_drive_b=0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3,
                      GPIO_PIN_RESET);
    n20_test.running = 0;
    /* An explicit stop cancels the automatic sequence until reinitialized. */
    n20_test.done = 1;
}

void N20_Brake(void)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    N20_Test_Stop();
    if(n20_test.ready){
        /* TB6612 short brake is selected by IN1=IN2=HIGH, independent of PWM. */
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3,GPIO_PIN_SET);
        htim1.Instance->EGR=TIM_EGR_UG;
        htim2.Instance->EGR=TIM_EGR_UG;
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_SET);
    }
    __set_PRIMASK(irq);
}

void N20_Test_Init(void)
{
    n20_test = (N20_TestState){0};
    N20_Test_Stop();
    /* Direction GPIO is separate from PWM: PA8/TIM1_CH1, PB10/TIM2_CH3. */
    GPIO_InitTypeDef direction = {0};
    direction.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    direction.Mode = GPIO_MODE_OUTPUT_PP;
    direction.Pull = GPIO_NOPULL;
    direction.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &direction);
    GPIO_InitTypeDef right_pwm={0};
    right_pwm.Pin=GPIO_PIN_10;right_pwm.Mode=GPIO_MODE_AF_PP;
    right_pwm.Pull=GPIO_NOPULL;right_pwm.Speed=GPIO_SPEED_FREQ_LOW;
    right_pwm.Alternate=GPIO_AF1_TIM2;HAL_GPIO_Init(GPIOB,&right_pwm);
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn,6,0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);

    /* TIM1 runs from APB2. Normalize CubeMX's current timing for 20 kHz. */
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0) clock *= 2U;
    n20_pwm_clock_hz=clock;
    uint32_t right_clock=HAL_RCC_GetPCLK1Freq();
    if((RCC->CFGR&RCC_CFGR_PPRE1)!=0)right_clock*=2U;
    n20_pwm_right_clock_hz=right_clock;
    /* 500 ns minimum ON pulse, above TB6612's documented switching dead time. */
    minimum_compare=(clock+1999999U)/2000000U;
    minimum_compare_right=(right_clock+1999999U)/2000000U;
    __HAL_TIM_DISABLE(&htim1);
    __HAL_TIM_SET_PRESCALER(&htim1, 0);
    __HAL_TIM_SET_AUTORELOAD(&htim1, clock / 20000U - 1U);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_DISABLE(&htim2);
    __HAL_TIM_SET_PRESCALER(&htim2,0);
    __HAL_TIM_SET_AUTORELOAD(&htim2,right_clock/20000U-1U);
    __HAL_TIM_SET_COUNTER(&htim2,0);
    TIM_OC_InitTypeDef pwm = {0};
    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.Pulse = 0;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    /* Both pins are main PWM outputs; no complementary inversion. */
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    pwm.OCIdleState = TIM_OCIDLESTATE_RESET;
    pwm.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    n20_test.status = HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1);
    if (n20_test.status != HAL_OK) return;
    n20_test.status = HAL_TIM_PWM_ConfigChannel(&htim2, &pwm, TIM_CHANNEL_3);
    if (n20_test.status != HAL_OK) return;
    htim1.Instance->EGR = TIM_EGR_UG;
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    n20_test.status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    if (n20_test.status != HAL_OK) return;
    n20_test.status = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    if (n20_test.status != HAL_OK) return;
    n20_test.status = HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    if (n20_test.status != HAL_OK) return;
    n20_test.status = HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    if (n20_test.status != HAL_OK) return;
    n20_wait_started = HAL_GetTick();
    n20_wait_duration = 3000U;
    n20_test.done = 0;
    n20_test.ready = 1;
}

void N20_SetDrive(int8_t motor_a_percent, int8_t motor_b_percent)
{
    N20_SetDriveFine((int16_t)motor_a_percent*10,(int16_t)motor_b_percent*10);
}

void N20_SetDriveFine(int16_t motor_a_tenths, int16_t motor_b_tenths)
{
    if(fractional_active)N20_Test_Stop();
    if (!n20_test.ready) return;
    int a = motor_a_tenths, b = motor_b_tenths;
    if (a > 1000) a = 1000;
    if (a < -1000) a = -1000;
    if (b > 1000) b = 1000;
    if (b < -1000) b = -1000;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    /* PID duty updates in the same direction must not drop STBY/reset GPIO every 20 ms. */
    if(n20_test.running && a*last_drive_a>0 && b*last_drive_b>0) {
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,N20_DutyCompare(period,a));
        __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,N20_DutyCompare(__HAL_TIM_GET_AUTORELOAD(&htim2)+1U,b));
        last_drive_a=a;last_drive_b=b;return;
    }
    N20_Test_Stop();
    if (a == 0 && b == 0) return;
    if (a != 0) HAL_GPIO_WritePin(GPIOA, a > 0 ? GPIO_PIN_0 : GPIO_PIN_1, GPIO_PIN_SET);
    if (b != 0) HAL_GPIO_WritePin(GPIOA, b > 0 ? GPIO_PIN_2 : GPIO_PIN_3, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, N20_DutyCompare(period,a));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, N20_DutyCompare(__HAL_TIM_GET_AUTORELOAD(&htim2)+1U,b));
    htim1.Instance->EGR = TIM_EGR_UG;
    htim2.Instance->EGR = TIM_EGR_UG;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    n20_test.running = 1;
    last_drive_a=a;last_drive_b=b;
}

static void SetDriveClosedLoop(float a,float b,uint8_t hold_zero)
{
    if(!n20_test.ready||!isfinite(a)||!isfinite(b)){N20_Test_Stop();return;}
    if(a>100)a=100;
    if(a< -100)a=-100;
    if(b>100)b=100;
    if(b< -100)b=-100;
    uint32_t period=__HAL_TIM_GET_AUTORELOAD(&htim1)+1U;
    uint32_t qa=N20_CompareQ(period,a),qb=N20_CompareQ(__HAL_TIM_GET_AUTORELOAD(&htim2)+1U,b);
    int sign_a=(a>0)-(a<0),sign_b=(b>0)-(b<0);
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(qa==0&&qb==0){
        if(hold_zero&&fractional_active&&n20_test.running){
            /* Zero PWM is a controller output, not a STOP command. */
            fractional_left=fractional_right=0;
            __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
            __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,0);
        }else N20_Test_Stop();
        __set_PRIMASK(irq);return;
    }
    if(!fractional_active || (sign_a&&last_drive_a&&sign_a!=last_drive_a) ||
       (sign_b&&last_drive_b&&sign_b!=last_drive_b)){
        N20_Test_Stop();
        /* Latch zero compare values before STBY can become high. */
        htim1.Instance->EGR=TIM_EGR_UG;
        htim2.Instance->EGR=TIM_EGR_UG;
        __HAL_TIM_CLEAR_FLAG(&htim1,TIM_FLAG_UPDATE);
        fractional_active=1;
    }
    if(sign_a&&!last_drive_a){
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_0|GPIO_PIN_1,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA,sign_a>0?GPIO_PIN_0:GPIO_PIN_1,GPIO_PIN_SET);
    }
    if(sign_b&&!last_drive_b){
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_2|GPIO_PIN_3,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA,sign_b>0?GPIO_PIN_2:GPIO_PIN_3,GPIO_PIN_SET);
    }
    if(sign_a)last_drive_a=sign_a;
    if(sign_b)last_drive_b=sign_b;
    fractional_left=qa;fractional_right=qb;
    /* ISR only writes CCR; it can never re-enable STBY after a watchdog stop. */
    __HAL_TIM_ENABLE_IT(&htim1,TIM_IT_UPDATE);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_SET);n20_test.running=1;
    __set_PRIMASK(irq);
}
void N20_SetDriveClosedLoop(float a,float b){SetDriveClosedLoop(a,b,0);}
void N20_SetDriveClosedLoopHold(float a,float b){SetDriveClosedLoop(a,b,1);}

void N20_PWMUpdateIRQ(void)
{
    if(__HAL_TIM_GET_FLAG(&htim1,TIM_FLAG_UPDATE)==RESET ||
       __HAL_TIM_GET_IT_SOURCE(&htim1,TIM_IT_UPDATE)==RESET)return;
    __HAL_TIM_CLEAR_IT(&htim1,TIM_IT_UPDATE);
    if(!fractional_active)return;
    uint32_t period=__HAL_TIM_GET_AUTORELOAD(&htim1)+1U;
    uint32_t a=N20_DitherPulseNext(fractional_left,&phase_left,minimum_compare,period);
    uint32_t b=N20_DitherPulseNext(fractional_right,&phase_right,minimum_compare_right,__HAL_TIM_GET_AUTORELOAD(&htim2)+1U);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,a);
    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,b);
    if(sample_periods<65535U){sum_left+=a;sum_right+=b;++sample_periods;}
}

static N20PWMReport PWMReport(uint8_t consume)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    N20PWMReport r={.period=__HAL_TIM_GET_AUTORELOAD(&htim1)+1U,
        .compare_left=htim1.Instance->CCR1,.compare_right=htim2.Instance->CCR3,
        .fractional=fractional_active,.samples=sample_periods,.clock_hz=n20_pwm_clock_hz,
        .ccmr1=htim1.Instance->CCMR1,.ccmr2=htim1.Instance->CCMR2,
        .ccer=htim1.Instance->CCER,.cr1=htim1.Instance->CR1,.bdtr=htim1.Instance->BDTR,
        .right_period=__HAL_TIM_GET_AUTORELOAD(&htim2)+1U,.right_clock_hz=n20_pwm_right_clock_hz,
        .right_ccmr2=htim2.Instance->CCMR2,.right_ccer=htim2.Instance->CCER,.right_cr1=htim2.Instance->CR1,
        .gpio_modes=((GPIOA->MODER>>16)&3U)|(((GPIOB->MODER>>20)&3U)<<2),
        .gpio_alts=(GPIOA->AFR[1]&15U)|(((GPIOB->AFR[1]>>8)&15U)<<4),
        .gpio_levels=((GPIOA->IDR>>8)&1U)|(((GPIOB->IDR>>10)&1U)<<1),
        .dir_levels=(GPIOA->ODR&15U)|((GPIOA->IDR&15U)<<4)|((GPIOA->MODER&255U)<<8)};
    uint32_t left=sum_left,right=sum_right,n=sample_periods;
    if(consume)sum_left=sum_right=sample_periods=0;
    __set_PRIMASK(irq);
    if(!n20_test.running)return r;
    if(!r.fractional){left=r.compare_left;right=r.compare_right;n=1;}
    if(n){r.average_left_u6=(uint32_t)((uint64_t)left*100000000ULL/((uint64_t)n*r.period));
          r.average_right_u6=(uint32_t)((uint64_t)right*100000000ULL/((uint64_t)n*r.right_period));}
    return r;
}
N20PWMReport N20_PWMReport(void){return PWMReport(1);}
N20PWMReport N20_PWMReportPeek(void){return PWMReport(0);}

