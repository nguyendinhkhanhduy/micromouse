#ifndef MPU_TEST_H
#define MPU_TEST_H
#include "main.h"
#define MPU_GYRO_CONFIG_VALUE 0x10U /* FS_SEL=2, +/-1000 dps */
#define MPU_GYRO_LSB_PER_DPS 32.8f
#define MPU_GYRO_CLIP_DPS 960.0f
typedef struct {
    HAL_StatusTypeDef status;
    uint8_t ready, valid, address7, who_am_i;
    uint8_t config_ok, failed_reg, observed_reg;
    int16_t ax, ay, az, gx, gy, gz, temperature_raw;
    float ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, temperature_c;
    uint32_t samples, errors;
    uint32_t i2c_error, read_ms; /* Captured after the last transaction. */
} MPU_TestState;
extern volatile MPU_TestState mpu_test;
void MPU_Test_Init(void);
void MPU_Test_Task(void);
/* One bounded read; caller selects cadence and HAL timeout. */
HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t timeout_ms);
#endif
