#ifndef N20_PWM_MOCK_HAL_H
#define N20_PWM_MOCK_HAL_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;
typedef struct {uint32_t ARR,CCR1,CCR3,CNT,PSC,EGR,SR,DIER,CCMR1,CCMR2,CCER,CR1,BDTR;} MockTIM;
typedef struct {MockTIM *Instance;} TIM_HandleTypeDef;
typedef struct {uint32_t BSRR,bits,set_calls,MODER,AFR[2],IDR,ODR;} MockGPIO;
typedef struct {uint32_t CFGR;} MockRCC;
typedef struct {uint32_t Pin,Mode,Pull,Speed,Alternate;} GPIO_InitTypeDef;
typedef struct {uint32_t OCMode,Pulse,OCPolarity,OCNPolarity,OCFastMode,OCIdleState,OCNIdleState;} TIM_OC_InitTypeDef;
extern MockGPIO mock_a,mock_b;extern MockRCC mock_rcc;
#define GPIOA (&mock_a)
#define GPIOB (&mock_b)
#define RCC (&mock_rcc)
#define GPIO_PIN_0 1U
#define GPIO_PIN_1 2U
#define GPIO_PIN_2 4U
#define GPIO_PIN_3 8U
#define GPIO_PIN_8 256U
#define GPIO_PIN_10 1024U
#define TIM_CCER_CC1P (1U<<1)
#define TIM_CCER_CC3NP (1U<<11)
#define GPIO_PIN_SET 1U
#define GPIO_PIN_RESET 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_AF1_TIM1 1U
#define GPIO_AF1_TIM2 1U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 0U
#define RCC_CFGR_PPRE2 1U
#define RCC_CFGR_PPRE1 2U
#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_3 3U
#define TIM_CHANNEL_ALL 15U
#define TIM_OCMODE_PWM1 1U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_LOW 1U
#define TIM_OCNPOLARITY_HIGH 0U
#define TIM_OCFAST_DISABLE 0U
#define TIM_OCIDLESTATE_RESET 0U
#define TIM_OCNIDLESTATE_RESET 0U
#define TIM_EGR_UG 1U
#define TIM_FLAG_UPDATE 1U
#define TIM_IT_UPDATE 1U
#define TIM1_UP_TIM10_IRQn 25
#define RESET 0U
uint32_t HAL_GPIO_ReadPin(MockGPIO *,uint32_t);
void HAL_Delay(uint32_t);
void MockTIM1Reset(void);
#define __HAL_RCC_TIM1_FORCE_RESET() MockTIM1Reset()
#define __HAL_RCC_TIM1_RELEASE_RESET() ((void)0)
#define __HAL_TIM_DISABLE(t) ((void)(t))
#define __HAL_TIM_SET_PRESCALER(t,v) ((t)->Instance->PSC=(v))
#define __HAL_TIM_SET_AUTORELOAD(t,v) ((t)->Instance->ARR=(v))
#define __HAL_TIM_SET_COUNTER(t,v) ((t)->Instance->CNT=(v))
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->CNT)
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->Instance->ARR)
#define __HAL_TIM_SET_COMPARE(t,c,v) ((c)==TIM_CHANNEL_1?((t)->Instance->CCR1=(v)):((t)->Instance->CCR3=(v)))
#define __HAL_TIM_DISABLE_IT(t,v) ((t)->Instance->DIER&=~(v))
#define __HAL_TIM_ENABLE_IT(t,v) ((t)->Instance->DIER|=(v))
#define __HAL_TIM_CLEAR_FLAG(t,v) ((t)->Instance->SR&=~(v))
#define __HAL_TIM_CLEAR_IT(t,v) ((t)->Instance->SR&=~(v))
#define __HAL_TIM_GET_FLAG(t,v) ((t)->Instance->SR&(v))
#define __HAL_TIM_GET_IT_SOURCE(t,v) ((t)->Instance->DIER&(v))
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t p){(void)p;}
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
void HAL_GPIO_WritePin(MockGPIO *,uint32_t,uint32_t);
void HAL_GPIO_Init(MockGPIO *,GPIO_InitTypeDef *);
void HAL_NVIC_SetPriority(int,int,int);
void HAL_NVIC_EnableIRQ(int);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *,TIM_OC_InitTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *,uint32_t);
#endif
