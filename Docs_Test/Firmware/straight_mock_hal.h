#ifndef STRAIGHT_MOCK_HAL_H
#define STRAIGHT_MOCK_HAL_H
#define __MAIN_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;
typedef struct {uint16_t cnt;} TIM_HandleTypeDef;
typedef struct {volatile uint32_t BSRR;} MockGPIO;
extern MockGPIO mock_gpio_b;
#define GPIOB (&mock_gpio_b)
#define GPIO_PIN_0 1U
#define __HAL_TIM_GET_COUNTER(t) ((t)->cnt)
uint32_t HAL_GetTick(void);
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t p){(void)p;}
#endif