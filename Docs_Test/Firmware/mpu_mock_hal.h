#ifndef MPU_MOCK_H
#define MPU_MOCK_H
#define __MAIN_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct {int unused;} I2C_HandleTypeDef;
#define I2C_MEMADD_SIZE_8BIT 1
#define USART1_IRQn 37
void HAL_NVIC_SetPriority(int,int,int);
void HAL_NVIC_EnableIRQ(int);
#define GPIOB ((void*)1)
#define GPIO_PIN_0 1
#define GPIO_PIN_RESET 0
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void HAL_GPIO_WritePin(void*,uint16_t,int);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef*,uint16_t,uint16_t,uint16_t,uint8_t*,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef*,uint16_t,uint16_t,uint16_t,uint8_t*,uint16_t,uint32_t);
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef*);
#endif