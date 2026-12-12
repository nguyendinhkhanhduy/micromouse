#include "avoid_mock_hal.h"
typedef struct { uint16_t counter; } TIM_HandleTypeDef;
uint16_t Mock_ReadCounter(TIM_HandleTypeDef *timer);
#define __HAL_TIM_GET_COUNTER(t) Mock_ReadCounter(t)
typedef struct { int unused; } UART_HandleTypeDef;
typedef struct { volatile uint32_t BSRR; } MockGPIO;
extern MockGPIO mock_gpio_b;
#define GPIOB (&mock_gpio_b)
#define GPIO_PIN_0 1U
#define USART1_IRQn 37
#define __HAL_UART_CLEAR_OREFLAG(u) ((void)(u))
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t p) { (void)p; }
void HAL_NVIC_SetPriority(int irq, int a, int b);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
